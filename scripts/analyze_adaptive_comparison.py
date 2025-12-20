#!/usr/bin/env python3
"""
Adaptive NDT Comparison Analysis

Statistical analysis and visualization of baseline vs adaptive NDT experiments.

Functionality:
  - Loads CSV files from multiple experiment runs
  - Aggregates metrics across runs (mean, std, RMSE)
  - Performs statistical tests (t-test for accuracy, Mann-Whitney for computational)
  - Generates comparison report with tables
  - Creates visualization plots (errors over time, box plots, computational metrics)

Usage:
  python3 analyze_adaptive_comparison.py \\
    --baseline-dir evaluation_results/adaptive_comparison_*/baseline \\
    --adaptive-dir evaluation_results/adaptive_comparison_*/adaptive \\
    --output-dir evaluation_results/adaptive_comparison_*/analysis
"""

import argparse
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy import stats
from pathlib import Path
import sys


def load_runs(run_dir):
    """Load all CSV files from multiple runs"""
    run_dir = Path(run_dir)
    dfs = []

    for run_path in sorted(run_dir.glob("run_*/evaluation.csv")):
        try:
            df = pd.read_csv(run_path)
            if len(df) > 0:
                dfs.append(df)
                print(f"  Loaded: {run_path.name} ({len(df)} samples)")
            else:
                print(f"  [WARN] Empty file: {run_path.name}")
        except Exception as e:
            print(f"  [ERROR] Failed to load {run_path.name}: {e}")

    return dfs


def aggregate_metrics(dfs):
    """Compute aggregate statistics across runs"""
    metrics = {
        'pos_2d_rmse': [],
        'pos_3d_rmse': [],
        'orient_rmse': [],
        'success_rate': [],
    }

    # Computational metrics (may not be present in all datasets)
    comp_metrics = {
        'avg_fitness': [],
        'avg_iterations': [],
        'avg_proc_time': []
    }

    for df in dfs:
        # Position 2D RMSE
        metrics['pos_2d_rmse'].append(
            np.sqrt(np.mean(df['pos_2d_error']**2))
        )

        # Position 3D RMSE
        metrics['pos_3d_rmse'].append(
            np.sqrt(np.mean(df['pos_3d_error']**2))
        )

        # Orientation RMSE
        metrics['orient_rmse'].append(
            np.sqrt(np.mean(df['orient_error_deg']**2))
        )

        # Success rate (< 1.0m position AND < 10° orientation)
        success = ((df['pos_2d_error'] < 1.0) &
                  (df['orient_error_deg'] < 10.0)).sum()
        metrics['success_rate'].append(100.0 * success / len(df))

        # Computational metrics (if available)
        if 'fitness_score' in df.columns:
            valid_fitness = df['fitness_score'].dropna()
            if len(valid_fitness) > 0:
                comp_metrics['avg_fitness'].append(valid_fitness.mean())

        if 'iterations' in df.columns:
            valid_iters = df['iterations'].dropna()
            if len(valid_iters) > 0:
                comp_metrics['avg_iterations'].append(valid_iters.mean())

        if 'processing_time_ms' in df.columns:
            valid_time = df['processing_time_ms'].dropna()
            if len(valid_time) > 0:
                comp_metrics['avg_proc_time'].append(valid_time.mean())

    # Merge computational metrics if available
    for key, values in comp_metrics.items():
        if len(values) > 0:
            metrics[key] = values

    return metrics


def statistical_comparison(baseline_metrics, adaptive_metrics):
    """Perform statistical tests and compute improvement metrics"""
    results = {}

    for metric_name in baseline_metrics.keys():
        baseline = np.array(baseline_metrics[metric_name])
        adaptive = np.array(adaptive_metrics[metric_name])

        if len(baseline) == 0 or len(adaptive) == 0:
            continue

        # Independent t-test (for normally distributed data)
        t_stat, p_value = stats.ttest_ind(baseline, adaptive)

        # Mann-Whitney U test (non-parametric alternative)
        u_stat, p_value_mw = stats.mannwhitneyu(baseline, adaptive, alternative='two-sided')

        # Effect size (Cohen's d)
        pooled_std = np.sqrt((np.var(baseline, ddof=1) + np.var(adaptive, ddof=1)) / 2)
        if pooled_std > 0:
            cohens_d = (np.mean(baseline) - np.mean(adaptive)) / pooled_std
        else:
            cohens_d = 0

        # Improvement percentage (negative = adaptive is better for error metrics)
        baseline_mean = np.mean(baseline)
        adaptive_mean = np.mean(adaptive)
        if baseline_mean != 0:
            improvement_pct = (baseline_mean - adaptive_mean) / abs(baseline_mean) * 100
        else:
            improvement_pct = 0

        results[metric_name] = {
            'baseline_mean': baseline_mean,
            'baseline_std': np.std(baseline, ddof=1),
            'baseline_min': np.min(baseline),
            'baseline_max': np.max(baseline),
            'adaptive_mean': adaptive_mean,
            'adaptive_std': np.std(adaptive, ddof=1),
            'adaptive_min': np.min(adaptive),
            'adaptive_max': np.max(adaptive),
            'improvement_pct': improvement_pct,
            'p_value': p_value,
            'p_value_mw': p_value_mw,
            'cohens_d': cohens_d,
            'significant': p_value < 0.05,
            'significant_mw': p_value_mw < 0.05
        }

    return results


def generate_report(stats, output_file):
    """Generate text comparison report"""
    lines = []
    lines.append("="*80)
    lines.append("ADAPTIVE NDT COMPARISON REPORT")
    lines.append("="*80)
    lines.append("")

    # Accuracy metrics
    lines.append("ACCURACY METRICS:")
    lines.append("-"*80)
    lines.append(f"{'Metric':<20} {'Baseline':<25} {'Adaptive':<25} {'Improve':>10} {'p-value':>10}")
    lines.append("-"*80)

    accuracy_metrics = ['pos_2d_rmse', 'pos_3d_rmse', 'orient_rmse', 'success_rate']
    for metric in accuracy_metrics:
        if metric in stats:
            s = stats[metric]
            sig = " *" if s['significant'] else ""
            lines.append(
                f"{metric:<20} "
                f"{s['baseline_mean']:>7.3f} ± {s['baseline_std']:<7.3f}   "
                f"{s['adaptive_mean']:>7.3f} ± {s['adaptive_std']:<7.3f}   "
                f"{s['improvement_pct']:>+7.1f}%   "
                f"{s['p_value']:>7.3f}{sig}"
            )

    lines.append("")

    # Computational metrics
    comp_metrics = ['avg_fitness', 'avg_iterations', 'avg_proc_time']
    has_comp_metrics = any(m in stats for m in comp_metrics)

    if has_comp_metrics:
        lines.append("COMPUTATIONAL METRICS:")
        lines.append("-"*80)
        lines.append(f"{'Metric':<20} {'Baseline':<25} {'Adaptive':<25} {'Change':>10} {'p-value':>10}")
        lines.append("-"*80)

        for metric in comp_metrics:
            if metric in stats:
                s = stats[metric]
                sig = " *" if s['significant'] else ""
                lines.append(
                    f"{metric:<20} "
                    f"{s['baseline_mean']:>7.3f} ± {s['baseline_std']:<7.3f}   "
                    f"{s['adaptive_mean']:>7.3f} ± {s['adaptive_std']:<7.3f}   "
                    f"{s['improvement_pct']:>+7.1f}%   "
                    f"{s['p_value']:>7.3f}{sig}"
                )
        lines.append("")

    # Statistical notes
    lines.append("NOTES:")
    lines.append("  * = statistically significant (p < 0.05, t-test)")
    lines.append("  Improvement % = (Baseline - Adaptive) / Baseline * 100")
    lines.append("    Positive % = Adaptive is better (lower error or higher success rate)")
    lines.append("    Negative % = Baseline is better")
    lines.append("")

    # Summary assessment
    lines.append("="*80)
    lines.append("SUMMARY ASSESSMENT")
    lines.append("="*80)

    # Check decision criteria
    pos_2d_improvement = stats.get('pos_2d_rmse', {}).get('improvement_pct', 0)
    pos_2d_significant = stats.get('pos_2d_rmse', {}).get('significant', False)
    orient_improvement = stats.get('orient_rmse', {}).get('improvement_pct', 0)
    orient_significant = stats.get('orient_rmse', {}).get('significant', False)

    proc_time_change = stats.get('avg_proc_time', {}).get('improvement_pct', 0)

    # Accuracy criterion
    accuracy_success = (
        (pos_2d_improvement >= 5.0 and pos_2d_significant) or
        (orient_improvement >= 10.0 and orient_significant)
    )

    # Computational cost criterion
    comp_acceptable = (proc_time_change >= -30.0)  # Negative means slower (adaptive takes more time)

    lines.append("")
    lines.append(f"1. Accuracy Improvement:")
    lines.append(f"   Position 2D: {pos_2d_improvement:+.1f}% (significant: {pos_2d_significant})")
    lines.append(f"   Orientation: {orient_improvement:+.1f}% (significant: {orient_significant})")
    lines.append(f"   → Criterion: ≥5% pos OR ≥10% orient improvement with p<0.05")
    lines.append(f"   → Result: {'✓ PASS' if accuracy_success else '✗ FAIL'}")
    lines.append("")

    lines.append(f"2. Computational Cost:")
    if 'avg_proc_time' in stats:
        lines.append(f"   Processing time change: {proc_time_change:+.1f}%")
        lines.append(f"   → Criterion: < 30% increase")
        lines.append(f"   → Result: {'✓ PASS' if comp_acceptable else '✗ FAIL'}")
    else:
        lines.append(f"   → No computational data available")
    lines.append("")

    # Overall recommendation
    if accuracy_success and comp_acceptable:
        recommendation = "✓ ENABLE Adaptive NDT (significant improvement with acceptable cost)"
    elif accuracy_success:
        recommendation = "⚠ CONDITIONAL (improved accuracy but high computational cost)"
    else:
        recommendation = "✗ DISABLE Adaptive NDT (insufficient improvement)"

    lines.append(f"RECOMMENDATION: {recommendation}")
    lines.append("="*80)

    report_text = "\n".join(lines)
    print(report_text)

    # Write to file
    with open(output_file, 'w') as f:
        f.write(report_text)


def plot_comparison(baseline_dfs, adaptive_dfs, output_dir):
    """Generate comparison plots"""
    output_dir = Path(output_dir)

    # Aggregate data
    baseline_combined = pd.concat(baseline_dfs, ignore_index=True)
    adaptive_combined = pd.concat(adaptive_dfs, ignore_index=True)

    # Plot 1: Errors over time
    fig, axes = plt.subplots(2, 1, figsize=(14, 10))

    # Normalize timestamps
    baseline_time = baseline_combined['timestamp'] - baseline_combined['timestamp'].min()
    adaptive_time = adaptive_combined['timestamp'] - adaptive_combined['timestamp'].min()

    # Position error
    axes[0].scatter(baseline_time, baseline_combined['pos_2d_error'],
                   alpha=0.3, s=10, c='blue', label='Baseline')
    axes[0].scatter(adaptive_time, adaptive_combined['pos_2d_error'],
                   alpha=0.3, s=10, c='red', label='Adaptive')
    axes[0].set_ylabel('Position Error 2D (m)', fontsize=12)
    axes[0].set_title('NDT Localization Error Comparison: Baseline vs Adaptive', fontsize=14, fontweight='bold')
    axes[0].legend(fontsize=10)
    axes[0].grid(True, alpha=0.3)
    axes[0].set_ylim(bottom=0)

    # Orientation error
    axes[1].scatter(baseline_time, baseline_combined['orient_error_deg'],
                   alpha=0.3, s=10, c='blue', label='Baseline')
    axes[1].scatter(adaptive_time, adaptive_combined['orient_error_deg'],
                   alpha=0.3, s=10, c='red', label='Adaptive')
    axes[1].set_xlabel('Time (s)', fontsize=12)
    axes[1].set_ylabel('Orientation Error (deg)', fontsize=12)
    axes[1].legend(fontsize=10)
    axes[1].grid(True, alpha=0.3)
    axes[1].set_ylim(bottom=0)

    plt.tight_layout()
    plt.savefig(output_dir / 'comparison_errors_over_time.png', dpi=150, bbox_inches='tight')
    plt.close()
    print(f"  Generated: comparison_errors_over_time.png")

    # Plot 2: Box plots
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))

    data_pos2d = [baseline_combined['pos_2d_error'], adaptive_combined['pos_2d_error']]
    data_pos3d = [baseline_combined['pos_3d_error'], adaptive_combined['pos_3d_error']]
    data_orient = [baseline_combined['orient_error_deg'], adaptive_combined['orient_error_deg']]

    axes[0].boxplot(data_pos2d, labels=['Baseline', 'Adaptive'])
    axes[0].set_ylabel('Position Error 2D (m)', fontsize=11)
    axes[0].set_title('Position 2D Error', fontsize=12, fontweight='bold')
    axes[0].grid(True, alpha=0.3, axis='y')

    axes[1].boxplot(data_pos3d, labels=['Baseline', 'Adaptive'])
    axes[1].set_ylabel('Position Error 3D (m)', fontsize=11)
    axes[1].set_title('Position 3D Error', fontsize=12, fontweight='bold')
    axes[1].grid(True, alpha=0.3, axis='y')

    axes[2].boxplot(data_orient, labels=['Baseline', 'Adaptive'])
    axes[2].set_ylabel('Orientation Error (deg)', fontsize=11)
    axes[2].set_title('Orientation Error', fontsize=12, fontweight='bold')
    axes[2].grid(True, alpha=0.3, axis='y')

    plt.suptitle('Error Distribution Comparison', fontsize=14, fontweight='bold', y=1.02)
    plt.tight_layout()
    plt.savefig(output_dir / 'comparison_boxplots.png', dpi=150, bbox_inches='tight')
    plt.close()
    print(f"  Generated: comparison_boxplots.png")

    # Plot 3: Computational metrics (if available)
    has_comp = ('fitness_score' in baseline_combined.columns and
                'fitness_score' in adaptive_combined.columns)

    if has_comp:
        fig, axes = plt.subplots(1, 3, figsize=(15, 5))

        # Fitness score
        baseline_fitness = baseline_combined['fitness_score'].dropna()
        adaptive_fitness = adaptive_combined['fitness_score'].dropna()
        if len(baseline_fitness) > 0 and len(adaptive_fitness) > 0:
            axes[0].boxplot([baseline_fitness, adaptive_fitness],
                           labels=['Baseline', 'Adaptive'])
            axes[0].set_ylabel('Fitness Score', fontsize=11)
            axes[0].set_title('Convergence Quality', fontsize=12, fontweight='bold')
            axes[0].grid(True, alpha=0.3, axis='y')

        # Iterations
        baseline_iters = baseline_combined['iterations'].dropna()
        adaptive_iters = adaptive_combined['iterations'].dropna()
        if len(baseline_iters) > 0 and len(adaptive_iters) > 0:
            axes[1].boxplot([baseline_iters, adaptive_iters],
                           labels=['Baseline', 'Adaptive'])
            axes[1].set_ylabel('Iterations', fontsize=11)
            axes[1].set_title('Optimization Steps', fontsize=12, fontweight='bold')
            axes[1].grid(True, alpha=0.3, axis='y')

        # Processing time
        baseline_time = baseline_combined['processing_time_ms'].dropna()
        adaptive_time = adaptive_combined['processing_time_ms'].dropna()
        if len(baseline_time) > 0 and len(adaptive_time) > 0:
            axes[2].boxplot([baseline_time, adaptive_time],
                           labels=['Baseline', 'Adaptive'])
            axes[2].set_ylabel('Processing Time (ms)', fontsize=11)
            axes[2].set_title('Computational Cost', fontsize=12, fontweight='bold')
            axes[2].grid(True, alpha=0.3, axis='y')

        plt.suptitle('Computational Metrics Comparison', fontsize=14, fontweight='bold', y=1.02)
        plt.tight_layout()
        plt.savefig(output_dir / 'comparison_computational.png', dpi=150, bbox_inches='tight')
        plt.close()
        print(f"  Generated: comparison_computational.png")


def main():
    parser = argparse.ArgumentParser(
        description='Analyze adaptive NDT comparison experiments',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('--baseline-dir', required=True, help='Directory with baseline runs')
    parser.add_argument('--adaptive-dir', required=True, help='Directory with adaptive runs')
    parser.add_argument('--output-dir', required=True, help='Output directory for analysis results')
    args = parser.parse_args()

    print("="*80)
    print("ADAPTIVE NDT COMPARISON ANALYSIS")
    print("="*80)
    print("")

    # Load data
    print("[1/4] Loading baseline data...")
    baseline_dfs = load_runs(args.baseline_dir)
    if len(baseline_dfs) == 0:
        print("[ERROR] No baseline data found!")
        sys.exit(1)

    print(f"  Total baseline runs: {len(baseline_dfs)}")
    print("")

    print("[2/4] Loading adaptive data...")
    adaptive_dfs = load_runs(args.adaptive_dir)
    if len(adaptive_dfs) == 0:
        print("[ERROR] No adaptive data found!")
        sys.exit(1)

    print(f"  Total adaptive runs: {len(adaptive_dfs)}")
    print("")

    # Aggregate metrics
    print("[3/4] Computing aggregate metrics...")
    baseline_metrics = aggregate_metrics(baseline_dfs)
    adaptive_metrics = aggregate_metrics(adaptive_dfs)

    # Statistical comparison
    stats = statistical_comparison(baseline_metrics, adaptive_metrics)
    print("  Statistical analysis complete")
    print("")

    # Generate outputs
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    print("[4/4] Generating outputs...")
    generate_report(stats, output_dir / 'comparison_report.txt')
    print(f"  Report saved: comparison_report.txt")

    plot_comparison(baseline_dfs, adaptive_dfs, output_dir)

    print("")
    print("="*80)
    print(f"Analysis complete! Results in: {output_dir}")
    print("="*80)


if __name__ == '__main__':
    main()
