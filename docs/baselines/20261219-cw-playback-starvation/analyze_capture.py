#!/usr/bin/env python3
"""Summarize the captured CW starvation event; requires NumPy for PCM analysis."""
import collections
import json
from pathlib import Path
import sys
import wave
import numpy as np

capture = Path(sys.argv[1])
rows = [json.loads(line) for line in (capture / 'status.jsonl').read_text().splitlines()]
result = {'states': dict(collections.Counter(row['state'] for row in rows)), 'tx_windows': []}
for generation in sorted({(row.get('tx') or {}).get('generation', 0) for row in rows}):
    tx = [row for row in rows if row['state'] == 'TX' and
          (row.get('tx') or {}).get('generation') == generation]
    if len(tx) < 2:
        continue
    first, last = tx[0], tx[-1]
    elapsed = last['monotonic_s'] - first['monotonic_s']
    a, b = first['tx'], last['tx']
    result['tx_windows'].append({
        'generation': generation, 'snapshots': len(tx), 'elapsed_s': elapsed,
        'first_sequence': first['sequence'], 'last_sequence': last['sequence'],
        'writer_samples_per_s': (b['writer']['samples'] - a['writer']['samples']) / elapsed,
        'completed_periods_delta': b['driver']['completed_periods'] - a['driver']['completed_periods'],
        'underrun_periods_delta': b['driver']['underrun_periods'] - a['driver']['underrun_periods'],
    })
with wave.open(str(capture / 'sidetone.wav')) as audio:
    rate = audio.getframerate()
    pcm = np.frombuffer(audio.readframes(audio.getnframes()), dtype='<i2').astype(np.int32)
# The first 50 seconds precede the final stop/restart. Natural 600 Hz zero
# crossings are single samples; count only >=0.25 ms near-zero spans. These
# spans are audio observations, not externally measured RF dropout lengths.
quiet = np.abs(pcm[:50 * rate]) <= 2
edges = np.flatnonzero(np.diff(np.r_[False, quiet, False]))
short = [(int(a), int(b)) for a, b in zip(edges[::2], edges[1::2])
         if 0.00025 * rate <= b - a < 0.03 * rate]
result['sidetone'] = {
    'sample_rate_hz': rate, 'frames': len(pcm), 'duration_s': len(pcm) / rate,
    'analysis_first_s': 50, 'near_zero_threshold_counts': 2,
    'short_near_zero_spans': len(short),
    'common_span_ms': collections.Counter(round((b - a) * 1000 / rate, 3)
                                          for a, b in short).most_common(10),
}
print(json.dumps(result, indent=2))
