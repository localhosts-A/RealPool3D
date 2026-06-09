use std::alloc::{GlobalAlloc, Layout, System};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::time::Instant;

use rust_billiards_gui::interaction::{self, Vec2};

#[global_allocator]
static GLOBAL: CountingAllocator = CountingAllocator;

static ALLOCATIONS: AtomicU64 = AtomicU64::new(0);
static ALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
static DEALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
static CURRENT_HEAP_BYTES: AtomicUsize = AtomicUsize::new(0);
static PEAK_HEAP_BYTES: AtomicUsize = AtomicUsize::new(0);

struct CountingAllocator;

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            record_alloc(layout.size());
        }
        pointer
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
        record_dealloc(layout.size());
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let resized = unsafe { System.realloc(pointer, layout, new_size) };
        if !resized.is_null() {
            record_dealloc(layout.size());
            record_alloc(new_size);
        }
        resized
    }
}

#[derive(Debug, Clone, Copy)]
struct AllocationSnapshot {
    allocations: u64,
    allocated_bytes: u64,
    deallocated_bytes: u64,
    peak_heap_bytes: usize,
}

#[derive(Debug, Clone)]
struct BenchOptions {
    iterations: u64,
    samples: u64,
    output_format: OutputFormat,
    baseline_path: Option<PathBuf>,
    threshold_ratio: f64,
    target_baseline_path: Option<PathBuf>,
    target_time_ratio: f64,
    target_memory_ratio: f64,
    target_throughput_ratio: f64,
    target_scope: TargetScope,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OutputFormat {
    Text,
    Json,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TargetScope {
    Aggregate,
    AllScenarios,
}

#[derive(Debug, Clone, Copy)]
struct TargetGate {
    time_ratio: f64,
    memory_ratio: f64,
    throughput_ratio: f64,
    scope: TargetScope,
}

#[derive(Debug, Clone, Copy)]
struct BenchScenario {
    name: &'static str,
    run: fn() -> Option<interaction::PotAngleAnalysis>,
}

#[derive(Debug, Clone, Copy, Default)]
struct SampleMetrics {
    measured_calls: u64,
    verified_results: u64,
    elapsed_seconds: f64,
    allocations: u64,
    allocated_bytes: u64,
    deallocated_bytes: u64,
    peak_heap_bytes: usize,
}

#[derive(Debug)]
struct ScenarioSummary {
    name: &'static str,
    samples: usize,
    measured_calls: u64,
    verified_results: u64,
    verified_failures: u64,
    elapsed_seconds: f64,
    mean_ms_per_iter: f64,
    median_ms_per_iter: f64,
    p95_ms_per_iter: f64,
    stddev_ms_per_iter: f64,
    iters_per_second: f64,
    allocations: u64,
    allocations_per_iter: f64,
    allocated_bytes: u64,
    allocated_bytes_per_iter: f64,
    deallocated_bytes: u64,
    peak_heap_bytes: usize,
}

#[derive(Debug)]
struct BaselineReport {
    format: String,
    scenarios: Vec<BaselineSummary>,
    aggregate: BaselineSummary,
}

#[derive(Debug)]
struct BaselineSummary {
    scenario: String,
    verified_failures: u64,
    mean_ms_per_iter: f64,
    p95_ms_per_iter: f64,
    iters_per_second: f64,
    allocations_per_iter: f64,
    allocated_bytes_per_iter: f64,
    peak_heap_bytes: usize,
}

const DEFAULT_ITERATIONS: u64 = 20;
const DEFAULT_SAMPLES: u64 = 1;
const DEFAULT_THRESHOLD_RATIO: f64 = 1.10;
const DEFAULT_TARGET_TIME_RATIO: f64 = 0.60;
const DEFAULT_TARGET_MEMORY_RATIO: f64 = 0.70;
const DEFAULT_TARGET_THROUGHPUT_RATIO: f64 = 1.50;
const SCENARIOS: [BenchScenario; 3] = [
    BenchScenario {
        name: "thick_cut",
        run: run_thick_cut,
    },
    BenchScenario {
        name: "thin_cut",
        run: run_thin_cut,
    },
    BenchScenario {
        name: "full_rack_thin_cut",
        run: run_full_rack_thin_cut,
    },
];

fn main() {
    let options = parse_options(std::env::args().skip(1)).unwrap_or_else(|message| {
        eprintln!("{message}");
        std::process::exit(2);
    });
    let baseline =
        load_optional_baseline(options.baseline_path.as_deref()).unwrap_or_else(|message| {
            eprintln!("{message}");
            std::process::exit(2);
        });
    let target_baseline = load_optional_baseline(options.target_baseline_path.as_deref())
        .unwrap_or_else(|message| {
            eprintln!("{message}");
            std::process::exit(2);
        });

    warm_up();

    let sample_count = options.samples as usize;
    let mut scenario_samples =
        SCENARIOS.map(|scenario| (scenario.name, Vec::with_capacity(sample_count)));
    let mut aggregate_samples = Vec::with_capacity(sample_count);

    for _ in 0..options.samples {
        let mut aggregate = SampleMetrics::default();
        for (scenario, (_, samples)) in SCENARIOS.iter().zip(scenario_samples.iter_mut()) {
            let sample = measure_scenario(*scenario, options.iterations);
            aggregate.combine(sample);
            samples.push(sample);
        }
        aggregate_samples.push(aggregate);
    }

    let scenario_summaries = scenario_samples
        .iter()
        .map(|(name, samples)| summarize_samples(name, samples))
        .collect::<Vec<_>>();
    let aggregate_summary = summarize_samples("all", &aggregate_samples);

    match options.output_format {
        OutputFormat::Text => {
            println!("shot_bench selected_cut_shots");
            println!("iterations={}", options.iterations);
            println!("samples={}", options.samples);

            for summary in &scenario_summaries {
                print_summary(summary);
            }

            print_summary(&aggregate_summary);
            print_legacy_summary(&aggregate_summary);
        }
        OutputFormat::Json => {
            println!(
                "{}",
                format_json_report(options.clone(), &scenario_summaries, &aggregate_summary)
            );
        }
    }

    let mut gate_failures = Vec::new();
    if aggregate_summary.verified_failures > 0 {
        gate_failures.push(format!(
            "any selected-shot result is not physics verified; verified_failures={}",
            aggregate_summary.verified_failures
        ));
    }
    if let Some(baseline) = baseline.as_ref() {
        match baseline_gate_failures(
            &scenario_summaries,
            &aggregate_summary,
            baseline,
            options.threshold_ratio,
        ) {
            Ok(mut failures) => gate_failures.append(&mut failures),
            Err(message) => {
                eprintln!("{message}");
                std::process::exit(2);
            }
        }
    }
    if let Some(target_baseline) = target_baseline.as_ref() {
        match target_gate_failures(
            &scenario_summaries,
            &aggregate_summary,
            target_baseline,
            TargetGate {
                time_ratio: options.target_time_ratio,
                memory_ratio: options.target_memory_ratio,
                throughput_ratio: options.target_throughput_ratio,
                scope: options.target_scope,
            },
        ) {
            Ok(mut failures) => gate_failures.append(&mut failures),
            Err(message) => {
                eprintln!("{message}");
                std::process::exit(2);
            }
        }
    }

    if !gate_failures.is_empty() {
        for failure in gate_failures {
            eprintln!("shot_bench failed: {failure}");
        }
        std::process::exit(1);
    }
}

fn parse_options(args: impl IntoIterator<Item = String>) -> Result<BenchOptions, String> {
    let mut options = BenchOptions {
        iterations: DEFAULT_ITERATIONS,
        samples: DEFAULT_SAMPLES,
        output_format: OutputFormat::Text,
        baseline_path: None,
        threshold_ratio: DEFAULT_THRESHOLD_RATIO,
        target_baseline_path: None,
        target_time_ratio: DEFAULT_TARGET_TIME_RATIO,
        target_memory_ratio: DEFAULT_TARGET_MEMORY_RATIO,
        target_throughput_ratio: DEFAULT_TARGET_THROUGHPUT_RATIO,
        target_scope: TargetScope::Aggregate,
    };
    let mut args = args.into_iter();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--iterations" | "-n" => {
                options.iterations = parse_positive_u64(&arg, args.next())?;
            }
            "--samples" | "-s" => {
                options.samples = parse_positive_u64(&arg, args.next())?;
            }
            "--format" => {
                options.output_format = parse_output_format(args.next())?;
            }
            "--baseline" => {
                options.baseline_path = Some(PathBuf::from(
                    args.next()
                        .ok_or_else(|| "--baseline requires a path".to_string())?,
                ));
            }
            "--threshold-ratio" => {
                options.threshold_ratio = parse_threshold_ratio(args.next())?;
            }
            "--target-baseline" => {
                options.target_baseline_path =
                    Some(PathBuf::from(args.next().ok_or_else(|| {
                        "--target-baseline requires a path".to_string()
                    })?));
            }
            "--target-time-ratio" => {
                options.target_time_ratio =
                    parse_target_lower_ratio("--target-time-ratio", args.next())?;
            }
            "--target-memory-ratio" => {
                options.target_memory_ratio =
                    parse_target_lower_ratio("--target-memory-ratio", args.next())?;
            }
            "--target-throughput-ratio" => {
                options.target_throughput_ratio = parse_target_throughput_ratio(args.next())?;
            }
            "--target-scope" => {
                options.target_scope = parse_target_scope(args.next())?;
            }
            "--help" | "-h" => {
                return Err(usage());
            }
            _ => return Err(format!("unknown argument: {arg}")),
        }
    }

    if options.iterations == 0 {
        return Err("--iterations must be greater than zero".to_string());
    }
    if options.samples == 0 {
        return Err("--samples must be greater than zero".to_string());
    }

    Ok(options)
}

fn parse_positive_u64(flag: &str, value: Option<String>) -> Result<u64, String> {
    value
        .ok_or_else(|| format!("{flag} requires a positive integer value"))?
        .parse::<u64>()
        .map_err(|_| format!("{flag} value must be a positive integer"))
}

fn parse_output_format(value: Option<String>) -> Result<OutputFormat, String> {
    match value.as_deref() {
        Some("text") => Ok(OutputFormat::Text),
        Some("json") => Ok(OutputFormat::Json),
        Some(other) => Err(format!("--format must be text or json, got {other}")),
        None => Err("--format requires text or json".to_string()),
    }
}

fn parse_threshold_ratio(value: Option<String>) -> Result<f64, String> {
    let ratio = value
        .ok_or_else(|| "--threshold-ratio requires a finite value >= 1.0".to_string())?
        .parse::<f64>()
        .map_err(|_| "--threshold-ratio requires a finite value >= 1.0".to_string())?;
    if ratio.is_finite() && ratio >= 1.0 {
        Ok(ratio)
    } else {
        Err("--threshold-ratio requires a finite value >= 1.0".to_string())
    }
}

fn parse_target_lower_ratio(flag: &str, value: Option<String>) -> Result<f64, String> {
    let ratio = value
        .ok_or_else(|| format!("{flag} requires a finite value in (0.0, 1.0]"))?
        .parse::<f64>()
        .map_err(|_| format!("{flag} requires a finite value in (0.0, 1.0]"))?;
    if ratio.is_finite() && ratio > 0.0 && ratio <= 1.0 {
        Ok(ratio)
    } else {
        Err(format!("{flag} requires a finite value in (0.0, 1.0]"))
    }
}

fn parse_target_throughput_ratio(value: Option<String>) -> Result<f64, String> {
    let ratio = value
        .ok_or_else(|| "--target-throughput-ratio requires a finite value >= 1.0".to_string())?
        .parse::<f64>()
        .map_err(|_| "--target-throughput-ratio requires a finite value >= 1.0".to_string())?;
    if ratio.is_finite() && ratio >= 1.0 {
        Ok(ratio)
    } else {
        Err("--target-throughput-ratio requires a finite value >= 1.0".to_string())
    }
}

fn parse_target_scope(value: Option<String>) -> Result<TargetScope, String> {
    match value
        .ok_or_else(|| "--target-scope requires aggregate or all-scenarios".to_string())?
        .as_str()
    {
        "aggregate" => Ok(TargetScope::Aggregate),
        "all-scenarios" => Ok(TargetScope::AllScenarios),
        _ => Err("--target-scope requires aggregate or all-scenarios".to_string()),
    }
}

fn usage() -> String {
    "usage: cargo run --release --bin shot_bench -- --iterations 20 --samples 3 [--format text|json] [--baseline path] [--threshold-ratio 1.10] [--target-baseline path] [--target-time-ratio 0.60] [--target-memory-ratio 0.70] [--target-throughput-ratio 1.50] [--target-scope aggregate|all-scenarios]".to_string()
}

fn warm_up() {
    for scenario in SCENARIOS {
        let analysis = (scenario.run)();
        std::hint::black_box(analysis);
    }
}

fn measure_scenario(scenario: BenchScenario, iterations: u64) -> SampleMetrics {
    reset_counters();
    let started = Instant::now();

    let mut verified_results = 0_u64;
    for _ in 0..iterations {
        let analysis = (scenario.run)();
        verified_results += u64::from(
            analysis
                .as_ref()
                .is_some_and(|analysis| analysis.physics_verified),
        );
        std::hint::black_box(analysis);
    }

    let elapsed_seconds = started.elapsed().as_secs_f64();
    let snapshot = allocation_snapshot();

    SampleMetrics {
        measured_calls: iterations,
        verified_results,
        elapsed_seconds,
        allocations: snapshot.allocations,
        allocated_bytes: snapshot.allocated_bytes,
        deallocated_bytes: snapshot.deallocated_bytes,
        peak_heap_bytes: snapshot.peak_heap_bytes,
    }
}

impl SampleMetrics {
    fn combine(&mut self, other: SampleMetrics) {
        self.measured_calls += other.measured_calls;
        self.verified_results += other.verified_results;
        self.elapsed_seconds += other.elapsed_seconds;
        self.allocations += other.allocations;
        self.allocated_bytes += other.allocated_bytes;
        self.deallocated_bytes += other.deallocated_bytes;
        self.peak_heap_bytes = self.peak_heap_bytes.max(other.peak_heap_bytes);
    }

    fn mean_ms_per_iter(self) -> f64 {
        self.elapsed_seconds * 1_000.0 / self.measured_calls as f64
    }
}

fn summarize_samples(name: &'static str, samples: &[SampleMetrics]) -> ScenarioSummary {
    let mut combined = SampleMetrics::default();
    let mut sample_means = Vec::with_capacity(samples.len());

    for sample in samples {
        combined.combine(*sample);
        sample_means.push(sample.mean_ms_per_iter());
    }

    let mean_ms_per_iter = combined.mean_ms_per_iter();
    let iters_per_second = combined.measured_calls as f64 / combined.elapsed_seconds;

    ScenarioSummary {
        name,
        samples: samples.len(),
        measured_calls: combined.measured_calls,
        verified_results: combined.verified_results,
        verified_failures: combined
            .measured_calls
            .saturating_sub(combined.verified_results),
        elapsed_seconds: combined.elapsed_seconds,
        mean_ms_per_iter,
        median_ms_per_iter: percentile(&sample_means, 0.50),
        p95_ms_per_iter: percentile(&sample_means, 0.95),
        stddev_ms_per_iter: stddev(&sample_means, mean_ms_per_iter),
        iters_per_second,
        allocations: combined.allocations,
        allocations_per_iter: combined.allocations as f64 / combined.measured_calls as f64,
        allocated_bytes: combined.allocated_bytes,
        allocated_bytes_per_iter: combined.allocated_bytes as f64 / combined.measured_calls as f64,
        deallocated_bytes: combined.deallocated_bytes,
        peak_heap_bytes: combined.peak_heap_bytes,
    }
}

fn percentile(values: &[f64], percentile: f64) -> f64 {
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    let index = ((sorted.len() as f64 * percentile).ceil() as usize).saturating_sub(1);
    sorted[index.min(sorted.len() - 1)]
}

fn stddev(values: &[f64], mean: f64) -> f64 {
    let variance = values
        .iter()
        .map(|value| {
            let delta = value - mean;
            delta * delta
        })
        .sum::<f64>()
        / values.len() as f64;
    variance.sqrt()
}

fn print_summary(summary: &ScenarioSummary) {
    println!("scenario={}", summary.name);
    println!("scenario={} samples={}", summary.name, summary.samples);
    println!(
        "scenario={} measured_calls={}",
        summary.name, summary.measured_calls
    );
    println!(
        "scenario={} verified_results={}",
        summary.name, summary.verified_results
    );
    println!(
        "scenario={} verified_failures={}",
        summary.name, summary.verified_failures
    );
    println!(
        "scenario={} elapsed_seconds={:.6}",
        summary.name, summary.elapsed_seconds
    );
    println!(
        "scenario={} mean_ms_per_iter={:.6}",
        summary.name, summary.mean_ms_per_iter
    );
    println!(
        "scenario={} median_ms_per_iter={:.6}",
        summary.name, summary.median_ms_per_iter
    );
    println!(
        "scenario={} p95_ms_per_iter={:.6}",
        summary.name, summary.p95_ms_per_iter
    );
    println!(
        "scenario={} stddev_ms_per_iter={:.6}",
        summary.name, summary.stddev_ms_per_iter
    );
    println!(
        "scenario={} iters_per_second={:.3}",
        summary.name, summary.iters_per_second
    );
    println!(
        "scenario={} allocations_total={}",
        summary.name, summary.allocations
    );
    println!(
        "scenario={} allocations_per_iter={:.3}",
        summary.name, summary.allocations_per_iter
    );
    println!(
        "scenario={} allocated_bytes_total={}",
        summary.name, summary.allocated_bytes
    );
    println!(
        "scenario={} allocated_bytes_per_iter={:.3}",
        summary.name, summary.allocated_bytes_per_iter
    );
    println!(
        "scenario={} deallocated_bytes_total={}",
        summary.name, summary.deallocated_bytes
    );
    println!(
        "scenario={} peak_heap_bytes={}",
        summary.name, summary.peak_heap_bytes
    );
}

fn print_legacy_summary(summary: &ScenarioSummary) {
    println!("measured_calls={}", summary.measured_calls);
    println!("verified_results={}", summary.verified_results);
    println!("verified_failures={}", summary.verified_failures);
    println!("elapsed_seconds={:.6}", summary.elapsed_seconds);
    println!("mean_ms_per_iter={:.6}", summary.mean_ms_per_iter);
    println!("median_ms_per_iter={:.6}", summary.median_ms_per_iter);
    println!("p95_ms_per_iter={:.6}", summary.p95_ms_per_iter);
    println!("stddev_ms_per_iter={:.6}", summary.stddev_ms_per_iter);
    println!("iters_per_second={:.3}", summary.iters_per_second);
    println!("allocations_total={}", summary.allocations);
    println!("allocations_per_iter={:.3}", summary.allocations_per_iter);
    println!("allocated_bytes_total={}", summary.allocated_bytes);
    println!(
        "allocated_bytes_per_iter={:.3}",
        summary.allocated_bytes_per_iter
    );
    println!("deallocated_bytes_total={}", summary.deallocated_bytes);
    println!("peak_heap_bytes={}", summary.peak_heap_bytes);
}

fn format_json_report(
    options: BenchOptions,
    scenario_summaries: &[ScenarioSummary],
    aggregate_summary: &ScenarioSummary,
) -> String {
    let mut output = String::new();
    output.push_str("{\"format\":\"shot_bench.v1\"");
    let _ = write!(
        output,
        ",\"iterations\":{},\"samples\":{}",
        options.iterations, options.samples
    );
    output.push_str(",\"scenarios\":[");
    for (index, summary) in scenario_summaries.iter().enumerate() {
        if index > 0 {
            output.push(',');
        }
        push_json_summary(&mut output, summary);
    }
    output.push_str("],\"aggregate\":");
    push_json_summary(&mut output, aggregate_summary);
    output.push('}');
    output
}

fn push_json_summary(output: &mut String, summary: &ScenarioSummary) {
    let escaped_name = json_escape_string(summary.name);
    let _ = write!(
        output,
        "{{\"scenario\":\"{}\",\"samples\":{},\"measured_calls\":{},\"verified_results\":{},\"verified_failures\":{},\"elapsed_seconds\":{:.6},\"mean_ms_per_iter\":{:.6},\"median_ms_per_iter\":{:.6},\"p95_ms_per_iter\":{:.6},\"stddev_ms_per_iter\":{:.6},\"iters_per_second\":{:.3},\"allocations_total\":{},\"allocations_per_iter\":{:.3},\"allocated_bytes_total\":{},\"allocated_bytes_per_iter\":{:.3},\"deallocated_bytes_total\":{},\"peak_heap_bytes\":{}}}",
        escaped_name,
        summary.samples,
        summary.measured_calls,
        summary.verified_results,
        summary.verified_failures,
        summary.elapsed_seconds,
        summary.mean_ms_per_iter,
        summary.median_ms_per_iter,
        summary.p95_ms_per_iter,
        summary.stddev_ms_per_iter,
        summary.iters_per_second,
        summary.allocations,
        summary.allocations_per_iter,
        summary.allocated_bytes,
        summary.allocated_bytes_per_iter,
        summary.deallocated_bytes,
        summary.peak_heap_bytes
    );
}

fn json_escape_string(value: &str) -> String {
    let mut escaped = String::with_capacity(value.len());
    for character in value.chars() {
        match character {
            '"' => escaped.push_str("\\\""),
            '\\' => escaped.push_str("\\\\"),
            '\n' => escaped.push_str("\\n"),
            '\r' => escaped.push_str("\\r"),
            '\t' => escaped.push_str("\\t"),
            character if character.is_control() => {
                let _ = write!(escaped, "\\u{:04x}", character as u32);
            }
            character => escaped.push(character),
        }
    }
    escaped
}

fn load_optional_baseline(path: Option<&Path>) -> Result<Option<BaselineReport>, String> {
    path.map(load_baseline_report).transpose()
}

fn load_baseline_report(path: &Path) -> Result<BaselineReport, String> {
    let contents = std::fs::read_to_string(path)
        .map_err(|error| format!("failed to read baseline {}: {error}", path.display()))?;
    parse_baseline_report(&contents)
}

fn parse_baseline_report(contents: &str) -> Result<BaselineReport, String> {
    let format = json_string_field(contents, "format")?;
    if format != "shot_bench.v1" {
        return Err("baseline format must be shot_bench.v1".to_string());
    }

    let scenarios_array = json_array_field(contents, "scenarios")?;
    let scenarios = split_json_objects(scenarios_array)?
        .into_iter()
        .map(parse_baseline_summary)
        .collect::<Result<Vec<_>, _>>()?;
    let aggregate = parse_baseline_summary(json_object_field(contents, "aggregate")?)?;
    let report = BaselineReport {
        format,
        scenarios,
        aggregate,
    };
    validate_baseline_report(report)
}

fn validate_baseline_report(report: BaselineReport) -> Result<BaselineReport, String> {
    if report.format != "shot_bench.v1" {
        return Err("baseline format must be shot_bench.v1".to_string());
    }
    if report.aggregate.scenario != "all" {
        return Err("baseline aggregate scenario must be all".to_string());
    }
    if report.aggregate.verified_failures > 0 {
        return Err("baseline aggregate must have verified_failures=0".to_string());
    }
    if let Some(failed) = report
        .scenarios
        .iter()
        .find(|summary| summary.verified_failures > 0)
    {
        return Err(format!(
            "baseline scenario {} must have verified_failures=0",
            failed.scenario
        ));
    }

    Ok(report)
}

fn baseline_gate_failures(
    scenario_summaries: &[ScenarioSummary],
    aggregate_summary: &ScenarioSummary,
    baseline: &BaselineReport,
    threshold_ratio: f64,
) -> Result<Vec<String>, String> {
    if !threshold_ratio.is_finite() || threshold_ratio < 1.0 {
        return Err("threshold ratio must be finite and >= 1.0".to_string());
    }

    let mut failures = Vec::new();
    for current in scenario_summaries {
        let baseline_summary = baseline
            .scenarios
            .iter()
            .find(|summary| summary.scenario == current.name)
            .ok_or_else(|| format!("baseline is missing scenario {}", current.name))?;
        compare_summary_to_baseline(
            current.name,
            current,
            baseline_summary,
            threshold_ratio,
            &mut failures,
        );
    }

    compare_summary_to_baseline(
        "all",
        aggregate_summary,
        &baseline.aggregate,
        threshold_ratio,
        &mut failures,
    );

    Ok(failures)
}

fn target_gate_failures(
    scenario_summaries: &[ScenarioSummary],
    aggregate_summary: &ScenarioSummary,
    baseline: &BaselineReport,
    gate: TargetGate,
) -> Result<Vec<String>, String> {
    if !gate.time_ratio.is_finite() || gate.time_ratio <= 0.0 || gate.time_ratio > 1.0 {
        return Err("target time ratio must be finite and in (0.0, 1.0]".to_string());
    }
    if !gate.memory_ratio.is_finite() || gate.memory_ratio <= 0.0 || gate.memory_ratio > 1.0 {
        return Err("target memory ratio must be finite and in (0.0, 1.0]".to_string());
    }
    if !gate.throughput_ratio.is_finite() || gate.throughput_ratio < 1.0 {
        return Err("target throughput ratio must be finite and >= 1.0".to_string());
    }

    let mut failures = Vec::new();
    if gate.scope == TargetScope::AllScenarios {
        for current in scenario_summaries {
            let baseline_summary = baseline
                .scenarios
                .iter()
                .find(|summary| summary.scenario == current.name)
                .ok_or_else(|| format!("target baseline is missing scenario {}", current.name))?;
            compare_summary_to_target(current.name, current, baseline_summary, gate, &mut failures);
        }
    }

    compare_summary_to_target(
        "all",
        aggregate_summary,
        &baseline.aggregate,
        gate,
        &mut failures,
    );

    Ok(failures)
}

fn compare_summary_to_baseline(
    scenario: &str,
    current: &ScenarioSummary,
    baseline: &BaselineSummary,
    threshold_ratio: f64,
    failures: &mut Vec<String>,
) {
    push_lower_is_better_failure(
        scenario,
        "mean_ms_per_iter",
        current.mean_ms_per_iter,
        baseline.mean_ms_per_iter,
        threshold_ratio,
        failures,
    );
    push_lower_is_better_failure(
        scenario,
        "p95_ms_per_iter",
        current.p95_ms_per_iter,
        baseline.p95_ms_per_iter,
        threshold_ratio,
        failures,
    );
    push_higher_is_better_failure(
        scenario,
        "iters_per_second",
        current.iters_per_second,
        baseline.iters_per_second,
        threshold_ratio,
        failures,
    );
    push_lower_is_better_failure(
        scenario,
        "allocations_per_iter",
        current.allocations_per_iter,
        baseline.allocations_per_iter,
        threshold_ratio,
        failures,
    );
    push_lower_is_better_failure(
        scenario,
        "allocated_bytes_per_iter",
        current.allocated_bytes_per_iter,
        baseline.allocated_bytes_per_iter,
        threshold_ratio,
        failures,
    );
    push_lower_is_better_failure(
        scenario,
        "peak_heap_bytes",
        current.peak_heap_bytes as f64,
        baseline.peak_heap_bytes as f64,
        threshold_ratio,
        failures,
    );
}

fn compare_summary_to_target(
    scenario: &str,
    current: &ScenarioSummary,
    baseline: &BaselineSummary,
    gate: TargetGate,
    failures: &mut Vec<String>,
) {
    push_lower_target_failure(
        scenario,
        "mean_ms_per_iter",
        current.mean_ms_per_iter,
        baseline.mean_ms_per_iter,
        gate.time_ratio,
        failures,
    );
    push_lower_target_failure(
        scenario,
        "p95_ms_per_iter",
        current.p95_ms_per_iter,
        baseline.p95_ms_per_iter,
        gate.time_ratio,
        failures,
    );
    push_higher_target_failure(
        scenario,
        "iters_per_second",
        current.iters_per_second,
        baseline.iters_per_second,
        gate.throughput_ratio,
        failures,
    );
    push_lower_target_failure(
        scenario,
        "allocations_per_iter",
        current.allocations_per_iter,
        baseline.allocations_per_iter,
        gate.memory_ratio,
        failures,
    );
    push_lower_target_failure(
        scenario,
        "allocated_bytes_per_iter",
        current.allocated_bytes_per_iter,
        baseline.allocated_bytes_per_iter,
        gate.memory_ratio,
        failures,
    );
    push_lower_target_failure(
        scenario,
        "peak_heap_bytes",
        current.peak_heap_bytes as f64,
        baseline.peak_heap_bytes as f64,
        gate.memory_ratio,
        failures,
    );
}

fn push_lower_is_better_failure(
    scenario: &str,
    metric: &str,
    current: f64,
    baseline: f64,
    threshold_ratio: f64,
    failures: &mut Vec<String>,
) {
    if !current.is_finite() || !baseline.is_finite() {
        failures.push(format!(
            "scenario={scenario} {metric} is not finite: current={current} baseline={baseline}"
        ));
        return;
    }

    let failed = if baseline == 0.0 {
        current > 0.0
    } else {
        current > baseline * threshold_ratio
    };
    if failed {
        failures.push(format!(
            "scenario={scenario} {metric} regressed: current={current:.6} baseline={baseline:.6} threshold_ratio={threshold_ratio:.3}"
        ));
    }
}

fn push_higher_is_better_failure(
    scenario: &str,
    metric: &str,
    current: f64,
    baseline: f64,
    threshold_ratio: f64,
    failures: &mut Vec<String>,
) {
    if !current.is_finite() || !baseline.is_finite() {
        failures.push(format!(
            "scenario={scenario} {metric} is not finite: current={current} baseline={baseline}"
        ));
        return;
    }

    if baseline > 0.0 && current < baseline / threshold_ratio {
        failures.push(format!(
            "scenario={scenario} {metric} regressed: current={current:.6} baseline={baseline:.6} threshold_ratio={threshold_ratio:.3}"
        ));
    }
}

fn push_lower_target_failure(
    scenario: &str,
    metric: &str,
    current: f64,
    baseline: f64,
    target_ratio: f64,
    failures: &mut Vec<String>,
) {
    if !current.is_finite() || !baseline.is_finite() {
        failures.push(format!(
            "scenario={scenario} {metric} is not finite: current={current} baseline={baseline}"
        ));
        return;
    }

    let passed = if baseline == 0.0 {
        current == 0.0
    } else {
        current <= baseline * target_ratio
    };
    if !passed {
        failures.push(format!(
            "scenario={scenario} {metric} target not met: current={current:.6} baseline={baseline:.6} target_ratio={target_ratio:.3}"
        ));
    }
}

fn push_higher_target_failure(
    scenario: &str,
    metric: &str,
    current: f64,
    baseline: f64,
    target_ratio: f64,
    failures: &mut Vec<String>,
) {
    if !current.is_finite() || !baseline.is_finite() {
        failures.push(format!(
            "scenario={scenario} {metric} is not finite: current={current} baseline={baseline}"
        ));
        return;
    }

    if baseline > 0.0 && current < baseline * target_ratio {
        failures.push(format!(
            "scenario={scenario} {metric} target not met: current={current:.6} baseline={baseline:.6} target_ratio={target_ratio:.3}"
        ));
    }
}

fn json_value_start<'a>(contents: &'a str, key: &str) -> Result<&'a str, String> {
    let pattern = format!("\"{key}\"");
    let key_index = contents
        .find(&pattern)
        .ok_or_else(|| format!("baseline schema is invalid: missing {key}"))?;
    let after_key = &contents[key_index + pattern.len()..];
    let colon_index = after_key
        .find(':')
        .ok_or_else(|| format!("baseline schema is invalid: missing ':' after {key}"))?;
    Ok(after_key[colon_index + 1..].trim_start())
}

fn json_string_field(contents: &str, key: &str) -> Result<String, String> {
    let value = json_value_start(contents, key)?;
    let rest = value
        .strip_prefix('"')
        .ok_or_else(|| format!("baseline schema is invalid: {key} must be a string"))?;
    let mut escaped = false;
    let mut output = String::new();
    for character in rest.chars() {
        if escaped {
            output.push(character);
            escaped = false;
        } else if character == '\\' {
            escaped = true;
        } else if character == '"' {
            return Ok(output);
        } else {
            output.push(character);
        }
    }

    Err(format!(
        "baseline schema is invalid: unterminated string for {key}"
    ))
}

fn json_number_field<T>(contents: &str, key: &str) -> Result<T, String>
where
    T: std::str::FromStr,
{
    let value = json_value_start(contents, key)?;
    let end = value
        .find(|character: char| character == ',' || character == '}' || character.is_whitespace())
        .unwrap_or(value.len());
    value[..end]
        .parse::<T>()
        .map_err(|_| format!("baseline schema is invalid: {key} must be numeric"))
}

fn json_array_field<'a>(contents: &'a str, key: &str) -> Result<&'a str, String> {
    let value = json_value_start(contents, key)?;
    extract_balanced(value, '[', ']')
}

fn json_object_field<'a>(contents: &'a str, key: &str) -> Result<&'a str, String> {
    let value = json_value_start(contents, key)?;
    extract_balanced(value, '{', '}')
}

fn extract_balanced(contents: &str, open: char, close: char) -> Result<&str, String> {
    let mut chars = contents.char_indices();
    let Some((start_index, first)) = chars.next() else {
        return Err("baseline schema is invalid: missing JSON value".to_string());
    };
    if first != open {
        return Err(format!(
            "baseline schema is invalid: expected {open} JSON value"
        ));
    }

    let mut depth = 1_usize;
    let mut in_string = false;
    let mut escaped = false;
    for (index, character) in chars {
        if in_string {
            if escaped {
                escaped = false;
            } else if character == '\\' {
                escaped = true;
            } else if character == '"' {
                in_string = false;
            }
            continue;
        }

        match character {
            '"' => in_string = true,
            character if character == open => depth += 1,
            character if character == close => {
                depth -= 1;
                if depth == 0 {
                    return Ok(&contents[start_index..=index]);
                }
            }
            _ => {}
        }
    }

    Err(format!(
        "baseline schema is invalid: unterminated {open}{close} JSON value"
    ))
}

fn split_json_objects(array: &str) -> Result<Vec<&str>, String> {
    let body = array
        .trim()
        .strip_prefix('[')
        .and_then(|value| value.strip_suffix(']'))
        .ok_or_else(|| "baseline schema is invalid: scenarios must be an array".to_string())?;
    let mut objects = Vec::new();
    let mut offset = 0_usize;
    while let Some(relative_start) = body[offset..].find('{') {
        let start = offset + relative_start;
        let object = extract_balanced(&body[start..], '{', '}')?;
        objects.push(&body[start..start + object.len()]);
        offset = start + object.len();
    }
    Ok(objects)
}

fn parse_baseline_summary(contents: &str) -> Result<BaselineSummary, String> {
    let summary = BaselineSummary {
        scenario: json_string_field(contents, "scenario")?,
        verified_failures: json_number_field(contents, "verified_failures")?,
        mean_ms_per_iter: json_number_field(contents, "mean_ms_per_iter")?,
        p95_ms_per_iter: json_number_field(contents, "p95_ms_per_iter")?,
        iters_per_second: json_number_field(contents, "iters_per_second")?,
        allocations_per_iter: json_number_field(contents, "allocations_per_iter")?,
        allocated_bytes_per_iter: json_number_field(contents, "allocated_bytes_per_iter")?,
        peak_heap_bytes: json_number_field(contents, "peak_heap_bytes")?,
    };

    let metrics = [
        ("mean_ms_per_iter", summary.mean_ms_per_iter),
        ("p95_ms_per_iter", summary.p95_ms_per_iter),
        ("iters_per_second", summary.iters_per_second),
        ("allocations_per_iter", summary.allocations_per_iter),
        ("allocated_bytes_per_iter", summary.allocated_bytes_per_iter),
    ];
    if let Some((metric, value)) = metrics
        .iter()
        .find(|(_, value)| !value.is_finite() || *value < 0.0)
    {
        return Err(format!(
            "baseline schema is invalid: scenario {} contains invalid {metric}={value}; metrics must be finite and non-negative",
            summary.scenario,
        ));
    }

    Ok(summary)
}

fn run_thick_cut() -> Option<interaction::PotAngleAnalysis> {
    interaction::analyze_pot_angle(
        Vec2::new(0.18, 0.50),
        None,
        3,
        4,
        &[(0, Vec2::new(0.18, 0.50)), (3, Vec2::new(0.62, 0.50))],
    )
    .ok()
    .flatten()
}

fn run_thin_cut() -> Option<interaction::PotAngleAnalysis> {
    interaction::analyze_pot_angle(
        Vec2::new(0.28, 0.74),
        None,
        3,
        3,
        &[(0, Vec2::new(0.28, 0.74)), (3, Vec2::new(0.62, 0.40))],
    )
    .ok()
    .flatten()
}

fn run_full_rack_thin_cut() -> Option<interaction::PotAngleAnalysis> {
    interaction::analyze_pot_angle(
        Vec2::new(0.28, 0.74),
        None,
        3,
        3,
        &full_rack_thin_cut_balls(),
    )
    .ok()
    .flatten()
}

fn full_rack_thin_cut_balls() -> [(u8, Vec2); 16] {
    [
        (0, Vec2::new(0.28, 0.74)),
        (3, Vec2::new(0.62, 0.40)),
        (1, Vec2::new(0.68, 0.40)),
        (2, Vec2::new(0.665, 0.46)),
        (4, Vec2::new(0.65, 0.52)),
        (8, Vec2::new(0.68, 0.52)),
        (6, Vec2::new(0.71, 0.52)),
        (7, Vec2::new(0.635, 0.58)),
        (9, Vec2::new(0.665, 0.58)),
        (10, Vec2::new(0.695, 0.58)),
        (11, Vec2::new(0.725, 0.58)),
        (12, Vec2::new(0.62, 0.64)),
        (13, Vec2::new(0.65, 0.64)),
        (14, Vec2::new(0.68, 0.64)),
        (15, Vec2::new(0.71, 0.64)),
        (5, Vec2::new(0.74, 0.64)),
    ]
}

fn reset_counters() {
    ALLOCATIONS.store(0, Ordering::Relaxed);
    ALLOCATED_BYTES.store(0, Ordering::Relaxed);
    DEALLOCATED_BYTES.store(0, Ordering::Relaxed);
    CURRENT_HEAP_BYTES.store(0, Ordering::Relaxed);
    PEAK_HEAP_BYTES.store(0, Ordering::Relaxed);
}

fn allocation_snapshot() -> AllocationSnapshot {
    AllocationSnapshot {
        allocations: ALLOCATIONS.load(Ordering::Relaxed),
        allocated_bytes: ALLOCATED_BYTES.load(Ordering::Relaxed),
        deallocated_bytes: DEALLOCATED_BYTES.load(Ordering::Relaxed),
        peak_heap_bytes: PEAK_HEAP_BYTES.load(Ordering::Relaxed),
    }
}

fn record_alloc(size: usize) {
    ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
    ALLOCATED_BYTES.fetch_add(size as u64, Ordering::Relaxed);
    let current = CURRENT_HEAP_BYTES
        .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |current| {
            Some(current.saturating_add(size))
        })
        .map_or(usize::MAX, |previous| previous.saturating_add(size));
    update_peak(current);
}

fn record_dealloc(size: usize) {
    DEALLOCATED_BYTES.fetch_add(size as u64, Ordering::Relaxed);
    let _ = CURRENT_HEAP_BYTES.fetch_update(Ordering::Relaxed, Ordering::Relaxed, |current| {
        Some(current.saturating_sub(size))
    });
}

fn update_peak(current: usize) {
    let mut peak = PEAK_HEAP_BYTES.load(Ordering::Relaxed);
    while current > peak {
        match PEAK_HEAP_BYTES.compare_exchange_weak(
            peak,
            current,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => break,
            Err(next_peak) => peak = next_peak,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn summary(name: &'static str, measured_calls: u64, verified_results: u64) -> ScenarioSummary {
        ScenarioSummary {
            name,
            samples: 2,
            measured_calls,
            verified_results,
            verified_failures: measured_calls - verified_results,
            elapsed_seconds: 1.25,
            mean_ms_per_iter: 12.5,
            median_ms_per_iter: 12.0,
            p95_ms_per_iter: 14.0,
            stddev_ms_per_iter: 0.5,
            iters_per_second: 80.0,
            allocations: 3,
            allocations_per_iter: 0.03,
            allocated_bytes: 96,
            allocated_bytes_per_iter: 0.96,
            deallocated_bytes: 32,
            peak_heap_bytes: 64,
        }
    }

    fn json_options() -> BenchOptions {
        BenchOptions {
            iterations: 7,
            samples: 2,
            output_format: OutputFormat::Json,
            baseline_path: None,
            threshold_ratio: DEFAULT_THRESHOLD_RATIO,
            target_baseline_path: None,
            target_time_ratio: DEFAULT_TARGET_TIME_RATIO,
            target_memory_ratio: DEFAULT_TARGET_MEMORY_RATIO,
            target_throughput_ratio: DEFAULT_TARGET_THROUGHPUT_RATIO,
            target_scope: TargetScope::Aggregate,
        }
    }

    #[test]
    fn parse_options_accepts_json_format() {
        let options = parse_options(
            ["--iterations", "7", "--samples", "2", "--format", "json"]
                .into_iter()
                .map(str::to_string),
        )
        .expect("json options");

        assert_eq!(options.output_format, OutputFormat::Json);
    }

    #[test]
    fn parse_options_accepts_baseline_and_default_threshold_ratio() {
        let options = parse_options(
            [
                "--iterations",
                "7",
                "--samples",
                "2",
                "--baseline",
                "docs/shot_bench-baseline.json",
            ]
            .into_iter()
            .map(str::to_string),
        )
        .expect("baseline options");

        assert_eq!(
            options.baseline_path.as_deref(),
            Some(std::path::Path::new("docs/shot_bench-baseline.json"))
        );
        assert!((options.threshold_ratio - DEFAULT_THRESHOLD_RATIO).abs() < f64::EPSILON);
    }

    #[test]
    fn parse_options_accepts_target_baseline_and_default_goal_ratios() {
        let options = parse_options(
            [
                "--target-baseline",
                "docs/shot_bench-target-baseline.json",
                "--target-scope",
                "all-scenarios",
            ]
            .into_iter()
            .map(str::to_string),
        )
        .expect("target baseline options");

        assert_eq!(
            options.target_baseline_path.as_deref(),
            Some(std::path::Path::new("docs/shot_bench-target-baseline.json"))
        );
        assert_eq!(options.target_scope, TargetScope::AllScenarios);
        assert!((options.target_time_ratio - DEFAULT_TARGET_TIME_RATIO).abs() < f64::EPSILON);
        assert!((options.target_memory_ratio - DEFAULT_TARGET_MEMORY_RATIO).abs() < f64::EPSILON);
        assert!(
            (options.target_throughput_ratio - DEFAULT_TARGET_THROUGHPUT_RATIO).abs()
                < f64::EPSILON
        );
    }

    #[test]
    fn parse_options_rejects_invalid_threshold_ratio() {
        let error = parse_options(
            ["--threshold-ratio", "0.99"]
                .into_iter()
                .map(str::to_string),
        )
        .expect_err("threshold below one must be rejected");

        assert!(error.contains("--threshold-ratio"));
    }

    #[test]
    fn parse_options_rejects_invalid_target_ratios() {
        let error = parse_options(
            ["--target-time-ratio", "1.01"]
                .into_iter()
                .map(str::to_string),
        )
        .expect_err("target time ratio above one should be rejected");

        assert!(error.contains("--target-time-ratio"));

        let error = parse_options(
            ["--target-throughput-ratio", "0.99"]
                .into_iter()
                .map(str::to_string),
        )
        .expect_err("target throughput ratio below one should be rejected");

        assert!(error.contains("--target-throughput-ratio"));

        let error = parse_options(
            ["--target-memory-ratio", "1.01"]
                .into_iter()
                .map(str::to_string),
        )
        .expect_err("target memory ratio above one should be rejected");

        assert!(error.contains("--target-memory-ratio"));
    }

    #[test]
    fn json_report_contains_machine_readable_benchmark_metrics() {
        let scenarios = [summary("thick_cut", 14, 14), summary("thin_cut", 14, 13)];
        let aggregate = summary("all", 28, 27);
        let json = format_json_report(json_options(), &scenarios, &aggregate);

        assert!(json.contains("\"format\":\"shot_bench.v1\""));
        assert!(json.contains("\"scenario\":\"thin_cut\""));
        assert!(json.contains("\"verified_failures\":1"));
        assert!(json.contains("\"iters_per_second\":80.000"));
        assert!(json.contains("\"aggregate\""));
    }

    #[test]
    fn json_report_escapes_scenario_names() {
        let scenarios = [summary("quote\"slash\\newline\n", 14, 14)];
        let aggregate = summary("all", 14, 14);
        let json = format_json_report(json_options(), &scenarios, &aggregate);

        assert!(json.contains("\"scenario\":\"quote\\\"slash\\\\newline\\n\""));
    }

    fn no_verified_result() -> Option<interaction::PotAngleAnalysis> {
        None
    }

    #[test]
    fn measure_scenario_counts_missing_analysis_as_verified_failure() {
        let scenario = BenchScenario {
            name: "missing",
            run: no_verified_result,
        };

        let summary = summarize_samples("missing", &[measure_scenario(scenario, 1)]);

        assert_eq!(summary.measured_calls, 1);
        assert_eq!(summary.verified_results, 0);
        assert_eq!(summary.verified_failures, 1);
    }

    #[test]
    fn parse_baseline_rejects_wrong_schema_format() {
        let error = parse_baseline_report(r#"{"format":"wrong"}"#)
            .expect_err("wrong schema must be rejected");

        assert!(error.contains("shot_bench.v1"));
    }

    #[test]
    fn parse_baseline_rejects_negative_metrics_as_schema_errors() {
        let scenarios = [
            summary("thick_cut", 14, 14),
            summary("thin_cut", 14, 14),
            summary("full_rack_thin_cut", 14, 14),
        ];
        let aggregate = summary("all", 42, 42);
        let json = format_json_report(json_options(), &scenarios, &aggregate)
            .replace("\"iters_per_second\":80.000", "\"iters_per_second\":-1.000");

        let error = parse_baseline_report(&json)
            .expect_err("negative throughput must be rejected as malformed baseline data");

        assert!(error.contains("non-negative"));
    }

    #[test]
    fn baseline_gate_accepts_current_json_report_as_baseline() {
        let scenarios = [
            summary("thick_cut", 14, 14),
            summary("thin_cut", 14, 14),
            summary("full_rack_thin_cut", 14, 14),
        ];
        let aggregate = summary("all", 42, 42);
        let json = format_json_report(json_options(), &scenarios, &aggregate);
        let baseline = parse_baseline_report(&json).expect("current json should parse");

        let failures =
            baseline_gate_failures(&scenarios, &aggregate, &baseline, DEFAULT_THRESHOLD_RATIO)
                .expect("baseline schema should match");

        assert!(failures.is_empty());
    }

    #[test]
    fn baseline_gate_fails_when_current_p95_exceeds_default_ratio() {
        let mut baseline_summary = summary("thin_cut", 10, 10);
        baseline_summary.p95_ms_per_iter = 100.0;
        let mut current_summary = summary("thin_cut", 10, 10);
        current_summary.p95_ms_per_iter = 111.0;
        let baseline = baseline_report(vec![baseline_summary], summary("all", 10, 10));

        let failures = baseline_gate_failures(
            &[current_summary],
            &summary("all", 10, 10),
            &baseline,
            DEFAULT_THRESHOLD_RATIO,
        )
        .expect("baseline should match scenarios");

        assert!(
            failures
                .iter()
                .any(|failure| failure.contains("p95_ms_per_iter"))
        );
    }

    #[test]
    fn baseline_gate_fails_when_current_throughput_drops_below_default_ratio() {
        let mut baseline_summary = summary("thin_cut", 10, 10);
        baseline_summary.iters_per_second = 100.0;
        let mut current_summary = summary("thin_cut", 10, 10);
        current_summary.iters_per_second = 90.0;
        let baseline = baseline_report(vec![baseline_summary], summary("all", 10, 10));

        let failures = baseline_gate_failures(
            &[current_summary],
            &summary("all", 10, 10),
            &baseline,
            DEFAULT_THRESHOLD_RATIO,
        )
        .expect("baseline should match scenarios");

        assert!(
            failures
                .iter()
                .any(|failure| failure.contains("iters_per_second"))
        );
    }

    #[test]
    fn baseline_gate_rejects_missing_current_scenario() {
        let baseline = baseline_report(vec![summary("thick_cut", 10, 10)], summary("all", 10, 10));

        let error = baseline_gate_failures(
            &[summary("thin_cut", 10, 10)],
            &summary("all", 10, 10),
            &baseline,
            DEFAULT_THRESHOLD_RATIO,
        )
        .expect_err("missing scenario should be a schema error");

        assert!(error.contains("thin_cut"));
    }

    #[test]
    fn target_gate_accepts_aggregate_when_current_meets_fixed_goals() {
        let baseline = baseline_report(
            vec![summary("thick_cut", 10, 10)],
            target_baseline_summary("all"),
        );
        let current = target_passing_summary("all");

        let failures = target_gate_failures(
            &[summary("thick_cut", 10, 10)],
            &current,
            &baseline,
            target_gate(),
        )
        .expect("target baseline should parse");

        assert!(failures.is_empty());
    }

    #[test]
    fn target_gate_fails_when_aggregate_mean_does_not_hit_fixed_goal() {
        let baseline = baseline_report(
            vec![summary("thick_cut", 10, 10)],
            target_baseline_summary("all"),
        );
        let mut current = target_passing_summary("all");
        current.mean_ms_per_iter = 61.0;

        let failures = target_gate_failures(
            &[summary("thick_cut", 10, 10)],
            &current,
            &baseline,
            target_gate(),
        )
        .expect("target baseline should parse");

        assert!(
            failures
                .iter()
                .any(|failure| failure.contains("mean_ms_per_iter target not met"))
        );
    }

    #[test]
    fn target_gate_fails_when_memory_or_throughput_goal_is_not_met() {
        let baseline = baseline_report(
            vec![summary("thick_cut", 10, 10)],
            target_baseline_summary("all"),
        );
        let mut memory_current = target_passing_summary("all");
        memory_current.allocated_bytes_per_iter = 71.0;
        let mut throughput_current = target_passing_summary("all");
        throughput_current.iters_per_second = 149.0;

        let memory_failures = target_gate_failures(
            &[summary("thick_cut", 10, 10)],
            &memory_current,
            &baseline,
            target_gate(),
        )
        .expect("target baseline should parse");
        let throughput_failures = target_gate_failures(
            &[summary("thick_cut", 10, 10)],
            &throughput_current,
            &baseline,
            target_gate(),
        )
        .expect("target baseline should parse");

        assert!(
            memory_failures
                .iter()
                .any(|failure| failure.contains("allocated_bytes_per_iter target not met"))
        );
        assert!(
            throughput_failures
                .iter()
                .any(|failure| failure.contains("iters_per_second target not met"))
        );
    }

    #[test]
    fn target_gate_all_scenarios_checks_each_scenario() {
        let baseline = baseline_report(
            vec![target_baseline_summary("thick_cut")],
            target_baseline_summary("all"),
        );
        let mut current_scenario = target_passing_summary("thick_cut");
        current_scenario.p95_ms_per_iter = 61.0;

        let failures = target_gate_failures(
            &[current_scenario],
            &target_passing_summary("all"),
            &baseline,
            TargetGate {
                scope: TargetScope::AllScenarios,
                ..target_gate()
            },
        )
        .expect("target baseline should parse");

        assert!(
            failures.iter().any(
                |failure| failure.contains("scenario=thick_cut p95_ms_per_iter target not met")
            )
        );
    }

    #[test]
    fn target_gate_all_scenarios_rejects_missing_target_baseline_scenario() {
        let baseline = baseline_report(
            vec![target_baseline_summary("thick_cut")],
            target_baseline_summary("all"),
        );

        let error = target_gate_failures(
            &[target_passing_summary("thin_cut")],
            &target_passing_summary("all"),
            &baseline,
            TargetGate {
                scope: TargetScope::AllScenarios,
                ..target_gate()
            },
        )
        .expect_err("missing target scenario should be a schema error");

        assert!(error.contains("target baseline is missing scenario thin_cut"));
    }

    fn baseline_report(
        scenarios: Vec<ScenarioSummary>,
        aggregate: ScenarioSummary,
    ) -> BaselineReport {
        let json = format_json_report(json_options(), &scenarios, &aggregate);

        parse_baseline_report(&json).expect("baseline fixture should parse")
    }

    fn target_baseline_summary(name: &'static str) -> ScenarioSummary {
        let mut summary = summary(name, 10, 10);
        summary.mean_ms_per_iter = 100.0;
        summary.p95_ms_per_iter = 100.0;
        summary.iters_per_second = 100.0;
        summary.allocations_per_iter = 100.0;
        summary.allocated_bytes_per_iter = 100.0;
        summary.peak_heap_bytes = 100;
        summary
    }

    fn target_passing_summary(name: &'static str) -> ScenarioSummary {
        let mut summary = summary(name, 10, 10);
        summary.mean_ms_per_iter = 60.0;
        summary.p95_ms_per_iter = 60.0;
        summary.iters_per_second = 150.0;
        summary.allocations_per_iter = 70.0;
        summary.allocated_bytes_per_iter = 70.0;
        summary.peak_heap_bytes = 70;
        summary
    }

    fn target_gate() -> TargetGate {
        TargetGate {
            time_ratio: DEFAULT_TARGET_TIME_RATIO,
            memory_ratio: DEFAULT_TARGET_MEMORY_RATIO,
            throughput_ratio: DEFAULT_TARGET_THROUGHPUT_RATIO,
            scope: TargetScope::Aggregate,
        }
    }
}
