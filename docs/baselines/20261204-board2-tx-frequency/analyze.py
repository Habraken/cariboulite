#!/usr/bin/env python3
"""Fit user-reported TX data. Optional --plot requires matplotlib; no hardware IO."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics


def analyze(data):
    rows = data['measurements']
    x = [r['requested_frequency_hz'] / 1e6 for r in rows]
    y = [r['reported_error_hz'] for r in rows]
    mean_x, mean_y = statistics.mean(x), statistics.mean(y)
    slope = sum((f-mean_x)*(e-mean_y) for f, e in zip(x, y)) / sum((f-mean_x)**2 for f in x)
    intercept = mean_y - slope*mean_x
    ppm_only = sum(f*e for f, e in zip(x, y)) / sum(f*f for f in x)
    previous = data['earlier_observation']

    def model(offset, ppm):
        residuals = [e-offset-ppm*f for f, e in zip(x, y)]
        prediction = offset + ppm*previous['requested_frequency_hz']/1e6
        return {
            'offset_hz': offset,
            'error_ppm': ppm,
            'rms_residual_hz': math.sqrt(statistics.mean(r*r for r in residuals)),
            'max_abs_residual_hz': max(abs(r) for r in residuals),
            'residuals_hz': residuals,
            'earlier_observation_predicted_error_hz': prediction,
            'earlier_observation_minus_prediction_hz': previous['reported_error_hz']-prediction,
            'repeat_comparisons': [
                {
                    'requested_frequency_hz': row['requested_frequency_hz'],
                    'reported_error_hz': row['reported_error_hz'],
                    'predicted_error_hz': offset+ppm*row['requested_frequency_hz']/1e6,
                    'reading_minus_prediction_hz': row['reported_error_hz']-offset-ppm*row['requested_frequency_hz']/1e6,
                    'change_from_earlier_observation_hz': row['reported_error_hz']-previous['reported_error_hz']
                    if row['requested_frequency_hz'] == previous['requested_frequency_hz'] else None,
                }
                for row in data.get('repeat_observations', [])
            ],
        }

    return {
        'formula': 'indicated_error_hz = offset_hz + requested_frequency_hz * error_ppm * 1e-6',
        'fit_method': 'Unweighted least squares; seven new readings only',
        'fitted_frequency_range_hz': [min(x)*1e6, max(x)*1e6],
        'affine': model(intercept, slope),
        'ppm_only': model(0, ppm_only),
        'status': 'Provisional; no independent post-correction validation or absolute uncertainty estimate',
        'limitations': data['limitations'],
        'reported_slow_drift': data.get('reported_slow_drift'),
        'eeprom_changed': False,
    }


def plot(data, result, destination):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    x = [r['requested_frequency_hz']/1e6 for r in data['measurements']]
    y = [r['reported_error_hz'] for r in data['measurements']]
    affine, ppm = result['affine'], result['ppm_only']
    prior = data['earlier_observation']
    prior_x, prior_y = prior['requested_frequency_hz']/1e6, prior['reported_error_hz']
    grid = [min(x)+(max(x)-min(x))*i/200 for i in range(201)]
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(9, 6.7), sharex=True,
                                    gridspec_kw={'height_ratios': [2, 1]}, layout='constrained')
    top.plot(grid, [affine['offset_hz']+affine['error_ppm']*f for f in grid],
             color='#22639c', label='Offset + ppm fit')
    top.plot(grid, [ppm['error_ppm']*f for f in grid], '--', color='#4c8756', label='Ppm-only fit')
    top.scatter(x, y, color='#22639c', zorder=3, label='New user-reported series')
    top.scatter([prior_x], [prior_y], marker='D', s=45, color='#c87816', zorder=4,
                label='Earlier 430.1 MHz reading (not fitted)')
    repeats = data.get('repeat_observations', [])
    if repeats:
        top.scatter([r['requested_frequency_hz']/1e6 for r in repeats],
                    [r['reported_error_hz'] for r in repeats], marker='X', s=65,
                    color='#9b3970', zorder=4, label='Follow-up repeat (not fitted)')
    top.set_ylabel('Indicated TX frequency error (Hz)')
    top.set_title('Board #2 TX frequency error — 4 December 2026\n'
                  'RSP2pro previously calibrated against the GPSDO; provisional data', fontsize=12)
    top.legend(fontsize=9)
    bottom.axhline(0, color='#888888', lw=0.8)
    bottom.scatter(x, affine['residuals_hz'], color='#22639c', zorder=3)
    bottom.scatter([prior_x], [affine['earlier_observation_minus_prediction_hz']],
                   marker='D', s=45, color='#c87816', zorder=3)
    if repeats:
        bottom.scatter([r['requested_frequency_hz']/1e6 for r in repeats],
                       [r['reading_minus_prediction_hz'] for r in affine['repeat_comparisons']],
                       marker='X', s=65, color='#9b3970', zorder=3)
    bottom.set_ylabel('Reading − affine fit (Hz)')
    bottom.set_xlabel('Requested carrier frequency (MHz)')
    for axis in (top, bottom):
        axis.grid(alpha=0.2)
    fig.savefig(destination/'frequency-error.png', dpi=180)
    fig.savefig(destination/'frequency-error.svg')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plot', action='store_true')
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    data = json.loads((directory/'measurements.json').read_text())
    result = analyze(data)
    (directory/'analysis.json').write_text(json.dumps(result, indent=2)+'\n')
    with (directory/'measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data['measurements'][0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(data['measurements'])
    if args.plot:
        plot(data, result, directory)
    print(json.dumps({key: result[key] for key in ('affine', 'ppm_only')}, indent=2))


if __name__ == '__main__':
    main()
