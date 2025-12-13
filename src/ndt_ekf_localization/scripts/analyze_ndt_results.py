#!/usr/bin/env python3
"""
NDT Results Analysis Script

Offline analysis of NDT evaluation data.

Reads CSV file from ndt_evaluation_node.py and generates:
  - Statistical summary (mean, RMS, max, success rate)
  - Error plots over time
  - Trajectory comparison plots
  - Error distribution histograms
  - Output figures and text report

Usage:
  python3 analyze_ndt_results.py ndt_evaluation.csv

Output:
  - ndt_analysis_report.txt: Text summary
  - ndt_error_plots.png: Error over time
  - ndt_trajectories.png: Trajectory comparison
  - ndt_histograms.png: Error distributions
"""

import sys
import argparse
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path


def load_evaluation_data(csv_file):
    """Load evaluation CSV file"""
    print(f'Loading evaluation data from: {csv_file}')
    df = pd.read_csv(csv_file)
    print(f'  Total samples: {len(df)}')
    print(f'  Sources: {df["source"].unique()}')
    return df


def compute_statistics(df, source, success_threshold_m=1.0, success_threshold_deg=10.0):
    """Compute error statistics for a specific source"""
    df_source = df[df['source'] == source]

    if len(df_source) == 0:
        return None

    pos_2d = df_source['pos_2d_error'].values
    pos_3d = df_source['pos_3d_error'].values
    orient = df_source['orient_error_deg'].values

    # Success rate
    success_count = np.sum((pos_2d < success_threshold_m) &
                          (orient < success_threshold_deg))
    success_rate = 100.0 * success_count / len(df_source)

    stats = {
        'count': len(df_source),
        'pos_2d_mean': np.mean(pos_2d),
        'pos_2d_std': np.std(pos_2d),
        'pos_2d_rms': np.sqrt(np.mean(pos_2d ** 2)),
        'pos_2d_median': np.median(pos_2d),
        'pos_2d_max': np.max(pos_2d),
        'pos_3d_mean': np.mean(pos_3d),
        'pos_3d_std': np.std(pos_3d),
        'pos_3d_rms': np.sqrt(np.mean(pos_3d ** 2)),
        'pos_3d_median': np.median(pos_3d),
        'pos_3d_max': np.max(pos_3d),
        'orient_mean': np.mean(orient),
        'orient_std': np.std(orient),
        'orient_rms': np.sqrt(np.mean(orient ** 2)),
        'orient_median': np.median(orient),
        'orient_max': np.max(orient),
        'success_rate': success_rate,
    }

    return stats


def print_statistics_report(df, output_file='ndt_analysis_report.txt'):
    """Print statistical summary to console and file"""
    sources = df['source'].unique()

    report_lines = ['=' * 80]
    report_lines.append('NDT LOCALIZATION EVALUATION REPORT')
    report_lines.append('=' * 80)
    report_lines.append('')

    for source in sources:
        stats = compute_statistics(df, source)
        if stats is None:
            continue

        report_lines.append(f'\n{source.upper()} ({stats["count"]} samples):')
        report_lines.append('-' * 80)

        report_lines.append('\nPosition Error (2D):')
        report_lines.append(f'  Mean:   {stats["pos_2d_mean"]:.4f} m')
        report_lines.append(f'  Std:    {stats["pos_2d_std"]:.4f} m')
        report_lines.append(f'  RMS:    {stats["pos_2d_rms"]:.4f} m')
        report_lines.append(f'  Median: {stats["pos_2d_median"]:.4f} m')
        report_lines.append(f'  Max:    {stats["pos_2d_max"]:.4f} m')

        report_lines.append('\nPosition Error (3D):')
        report_lines.append(f'  Mean:   {stats["pos_3d_mean"]:.4f} m')
        report_lines.append(f'  Std:    {stats["pos_3d_std"]:.4f} m')
        report_lines.append(f'  RMS:    {stats["pos_3d_rms"]:.4f} m')
        report_lines.append(f'  Median: {stats["pos_3d_median"]:.4f} m')
        report_lines.append(f'  Max:    {stats["pos_3d_max"]:.4f} m')

        report_lines.append('\nOrientation Error:')
        report_lines.append(f'  Mean:   {stats["orient_mean"]:.2f}°')
        report_lines.append(f'  Std:    {stats["orient_std"]:.2f}°')
        report_lines.append(f'  RMS:    {stats["orient_rms"]:.2f}°')
        report_lines.append(f'  Median: {stats["orient_median"]:.2f}°')
        report_lines.append(f'  Max:    {stats["orient_max"]:.2f}°')

        report_lines.append(f'\nSuccess Rate: {stats["success_rate"]:.1f}% '
                          f'(< 1.0m position, < 10° orientation)')

    report_lines.append('\n' + '=' * 80)

    # Print to console
    report_text = '\n'.join(report_lines)
    print(report_text)

    # Write to file
    with open(output_file, 'w') as f:
        f.write(report_text)
    print(f'\nReport saved to: {output_file}')


def plot_error_over_time(df, output_file='ndt_error_plots.png'):
    """Plot error metrics over time"""
    fig, axes = plt.subplots(3, 1, figsize=(14, 10))
    sources = df['source'].unique()
    colors = {'ndt_scan_map': 'blue', 'ndt_scan_scan': 'red', 'ekf_global': 'green'}

    for source in sources:
        df_source = df[df['source'] == source]
        time = df_source['timestamp'].values - df_source['timestamp'].values[0]
        color = colors.get(source, 'gray')
        label = source.replace('_', ' ').title()

        # Position 2D error
        axes[0].plot(time, df_source['pos_2d_error'].values,
                    label=label, color=color, alpha=0.7, linewidth=1)

        # Position 3D error
        axes[1].plot(time, df_source['pos_3d_error'].values,
                    label=label, color=color, alpha=0.7, linewidth=1)

        # Orientation error
        axes[2].plot(time, df_source['orient_error_deg'].values,
                    label=label, color=color, alpha=0.7, linewidth=1)

    axes[0].set_ylabel('Position Error 2D (m)', fontsize=12)
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    axes[1].set_ylabel('Position Error 3D (m)', fontsize=12)
    axes[1].grid(True, alpha=0.3)
    axes[1].legend()

    axes[2].set_xlabel('Time (seconds)', fontsize=12)
    axes[2].set_ylabel('Orientation Error (deg)', fontsize=12)
    axes[2].grid(True, alpha=0.3)
    axes[2].legend()

    plt.suptitle('NDT Localization Error Over Time', fontsize=14, fontweight='bold')
    plt.tight_layout()
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f'Error plots saved to: {output_file}')


def plot_trajectories(df, output_file='ndt_trajectories.png'):
    """Plot 2D trajectory comparison"""
    fig, ax = plt.subplots(figsize=(12, 10))

    # Ground truth trajectory (from any source, they should all have same GT)
    df_first = df[df['source'] == df['source'].unique()[0]]
    ax.plot(df_first['gt_x'].values, df_first['gt_y'].values,
           'k-', label='Ground Truth', linewidth=2, alpha=0.8)

    # Estimated trajectories
    sources = df['source'].unique()
    colors = {'ndt_scan_map': 'blue', 'ndt_scan_scan': 'red', 'ekf_global': 'green'}

    for source in sources:
        df_source = df[df['source'] == source]
        color = colors.get(source, 'gray')
        label = source.replace('_', ' ').title()

        ax.plot(df_source['est_x'].values, df_source['est_y'].values,
               color=color, label=label, linewidth=1.5, alpha=0.7)

    # Start and end points
    ax.plot(df_first['gt_x'].iloc[0], df_first['gt_y'].iloc[0],
           'go', markersize=12, label='Start', zorder=10)
    ax.plot(df_first['gt_x'].iloc[-1], df_first['gt_y'].iloc[-1],
           'ro', markersize=12, label='End', zorder=10)

    ax.set_xlabel('X (meters)', fontsize=12)
    ax.set_ylabel('Y (meters)', fontsize=12)
    ax.set_title('Trajectory Comparison (2D)', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=10)
    ax.axis('equal')

    plt.tight_layout()
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f'Trajectory plot saved to: {output_file}')


def plot_error_histograms(df, output_file='ndt_histograms.png'):
    """Plot error distribution histograms"""
    sources = df['source'].unique()
    n_sources = len(sources)

    fig, axes = plt.subplots(n_sources, 2, figsize=(14, 5 * n_sources))
    if n_sources == 1:
        axes = axes.reshape(1, -1)

    for i, source in enumerate(sources):
        df_source = df[df['source'] == source]
        label = source.replace('_', ' ').title()

        # Position error histogram
        axes[i, 0].hist(df_source['pos_2d_error'].values, bins=50,
                       color='blue', alpha=0.7, edgecolor='black')
        axes[i, 0].axvline(df_source['pos_2d_error'].mean(), color='red',
                          linestyle='--', linewidth=2, label='Mean')
        axes[i, 0].axvline(df_source['pos_2d_error'].median(), color='green',
                          linestyle='--', linewidth=2, label='Median')
        axes[i, 0].set_xlabel('Position Error 2D (m)', fontsize=11)
        axes[i, 0].set_ylabel('Frequency', fontsize=11)
        axes[i, 0].set_title(f'{label} - Position Error Distribution', fontsize=12)
        axes[i, 0].legend()
        axes[i, 0].grid(True, alpha=0.3)

        # Orientation error histogram
        axes[i, 1].hist(df_source['orient_error_deg'].values, bins=50,
                       color='orange', alpha=0.7, edgecolor='black')
        axes[i, 1].axvline(df_source['orient_error_deg'].mean(), color='red',
                          linestyle='--', linewidth=2, label='Mean')
        axes[i, 1].axvline(df_source['orient_error_deg'].median(), color='green',
                          linestyle='--', linewidth=2, label='Median')
        axes[i, 1].set_xlabel('Orientation Error (deg)', fontsize=11)
        axes[i, 1].set_ylabel('Frequency', fontsize=11)
        axes[i, 1].set_title(f'{label} - Orientation Error Distribution', fontsize=12)
        axes[i, 1].legend()
        axes[i, 1].grid(True, alpha=0.3)

    plt.suptitle('Error Distribution Histograms', fontsize=14, fontweight='bold')
    plt.tight_layout()
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f'Histogram plots saved to: {output_file}')


def main():
    parser = argparse.ArgumentParser(description='Analyze NDT evaluation results')
    parser.add_argument('csv_file', help='Path to evaluation CSV file')
    parser.add_argument('--output-dir', default='.', help='Output directory for plots and report')

    args = parser.parse_args()

    # Check CSV file exists
    if not Path(args.csv_file).exists():
        print(f'Error: CSV file not found: {args.csv_file}')
        sys.exit(1)

    # Create output directory
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    # Load data
    df = load_evaluation_data(args.csv_file)

    if len(df) == 0:
        print('Error: No data in CSV file')
        sys.exit(1)

    # Generate outputs
    print('\nGenerating analysis...')

    print_statistics_report(df, output_dir / 'ndt_analysis_report.txt')
    plot_error_over_time(df, output_dir / 'ndt_error_plots.png')
    plot_trajectories(df, output_dir / 'ndt_trajectories.png')
    plot_error_histograms(df, output_dir / 'ndt_histograms.png')

    print('\nAnalysis complete!')
    print(f'Output files in: {output_dir}')


if __name__ == '__main__':
    main()
