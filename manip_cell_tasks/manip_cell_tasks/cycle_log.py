"""Write every pick and place attempt to a CSV file and add up the results."""

import csv
from datetime import datetime
from pathlib import Path

COLUMNS = [
    'time', 'cycle', 'object_id', 'attempt',
    'error_code', 'message', 'cycle_time_s', 'decision',
]


class CycleLog:

    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.cycle_times = []  # seconds, successful attempts only
        with open(self.path, 'w', newline='') as file:
            csv.writer(file).writerow(COLUMNS)

    def add(self, cycle, job, attempt, result, decision):
        """Add one attempt. The file is closed each time, so a crash loses nothing."""
        with open(self.path, 'a', newline='') as file:
            csv.writer(file).writerow([
                datetime.now().isoformat(timespec='seconds'), cycle,
                job.object_id, attempt, result.error_code, result.message,
                f'{result.cycle_time_s:.3f}', decision.value,
            ])
        if result.error_code == result.SUCCESS:
            self.cycle_times.append(result.cycle_time_s)

    def summary(self, cycles):
        """Return the success rate and the average time as text."""
        done = len(self.cycle_times)
        if cycles == 0:
            return 'No cycles were run'
        text = f'{done} of {cycles} cycles succeeded ({100 * done / cycles:.0f}%)'
        if done:
            text += f', average cycle time {sum(self.cycle_times) / done:.1f} s'
        return text
