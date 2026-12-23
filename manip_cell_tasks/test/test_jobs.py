from pathlib import Path

from manip_cell_tasks.jobs import Job, load_jobs
import pytest

CONFIG = Path(__file__).parent.parent / 'config' / 'jobs.yaml'


def write(tmp_path, text):
    path = tmp_path / 'jobs.yaml'
    path.write_text(text)
    return path


def test_reads_a_job(tmp_path):
    path = write(
        tmp_path, 'jobs: [{object_id: a, pick: [0.5, 0, 0.23], place: [0.5, 0.3, 0.23]}]')
    assert load_jobs(path) == [Job('a', (0.5, 0.0, 0.23), (0.5, 0.3, 0.23))]


@pytest.mark.parametrize('text', [
    '',
    'jobs: []',
    'jobs: [part_green]',
    'jobs: [{object_id: a, pick: [0.5, 0.0], place: [0.5, 0.3, 0.23]}]',
    'jobs: [{object_id: a, pick: [0.5, 0.0, here], place: [0.5, 0.3, 0.23]}]',
])
def test_rejects_a_bad_file(tmp_path, text):
    with pytest.raises(ValueError):
        load_jobs(write(tmp_path, text))


def test_default_jobs_can_repeat():
    """The list must end with every part back where it started."""
    where = {}
    start = {}
    for job in load_jobs(CONFIG):
        start.setdefault(job.object_id, job.pick)
        assert where.get(job.object_id, job.pick) == job.pick
        where[job.object_id] = job.place
    assert where == start
