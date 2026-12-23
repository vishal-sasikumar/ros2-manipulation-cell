"""Read the job list from a YAML file."""

from dataclasses import dataclass

import yaml


@dataclass(frozen=True)
class Job:
    object_id: str
    pick: tuple[float, float, float]
    place: tuple[float, float, float]


def _read_position(entry, key, number):
    value = entry.get(key)
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f'job {number}: {key} must be a list [x, y, z]')
    try:
        return tuple(float(v) for v in value)
    except (TypeError, ValueError):
        raise ValueError(f'job {number}: {key} must contain numbers') from None


def load_jobs(path):
    """Return the jobs in the file. Raise ValueError if the file is wrong."""
    with open(path) as file:
        data = yaml.safe_load(file)
    entries = data.get('jobs') if isinstance(data, dict) else None
    if not isinstance(entries, list) or not entries:
        raise ValueError('the file needs a list called "jobs"')

    jobs = []
    for number, entry in enumerate(entries, start=1):
        if not isinstance(entry, dict):
            raise ValueError(f'job {number}: must have object_id, pick and place')
        jobs.append(Job(
            object_id=str(entry.get('object_id', '')),
            pick=_read_position(entry, 'pick', number),
            place=_read_position(entry, 'place', number),
        ))
    return jobs
