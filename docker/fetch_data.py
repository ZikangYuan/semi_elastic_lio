#!/usr/bin/env python3
"""Fetch complete public sequences of the paper and their ground truth.

usage: python3 docker/fetch_data.py <data> [sequence ...]     (standard library, can be resumed)

Default: utbm_3 (1.1 GB). All four, nclt_16 utbm_2 utbm_3 urban08, take 9.5 GB.

* nclt_16 is the day 2013-01-10 of the NCLT dataset: raw LiDAR and sensor archives, ground truth.
* utbm_2 and utbm_3 are the bags without images of the UTBM robocar dataset (2019-01-31 and
  2019-04-18), complete for LiDAR and IMU.
* urban08 is `kaist_1.bag` in the Google Drive folder of the README. In the paper it is "kaist 2".
The ground truth of UTBM and KAIST comes from the Google Drive folder of the authors (TUM format).
"""
import concurrent.futures
import http.client
import pathlib
import sys
import time
import urllib.request

NCLT = "https://s3.us-east-2.amazonaws.com/nclt.perl.engin.umich.edu/"
DRIVE = "https://drive.usercontent.google.com/download?export=download&confirm=t&id="
UTBM = "https://drive.utbm.fr/s/{}/download"
FILES = {  # sequence: (file, url, size in bytes; None for the small ground truth files)
    "nclt_16": [
        ("groundtruth_2013-01-10.csv", NCLT + "ground_truth/groundtruth_2013-01-10.csv", 20669309),
        ("2013-01-10_sen.tar.gz", NCLT + "sensor_data/2013-01-10_sen.tar.gz", 21669014),
        ("2013-01-10_vel.tar.gz", NCLT + "velodyne_data/2013-01-10_vel.tar.gz", 2926183916)],
    "utbm_2": [
        ("utbm_2_gt.txt", DRIVE + "17WMw8diqpBS5L2F6UiwjFfRqlugTkFUm", None),
        ("utbm_2.bag", UTBM.format("mG5stpoQ5ge79sc"), 1629358144)],
    "utbm_3": [
        ("utbm_3_gt.txt", DRIVE + "1yY6i70BtDUXafjPIWEc9l9_jyhD-VQD2", None),
        ("utbm_3.bag", UTBM.format("DcZkC9XLJEMcFWg"), 1135281324)],
    "urban08": [
        ("urban08_gt.txt", DRIVE + "1odWVZPHuckUPuHleYstqAfUhPURt_6Ch", None),
        ("urban08.bag", DRIVE + "1Ev44zqKOerwfdKkhxztr6B5RgnqIErZo", 3765917138)],
}
BLOCK = 32_000_000  # bytes per request
THREADS = 4         # the servers give 0.3 to 2 MB/s per connection
TRIES = 30


def fetch_block(url, first, last, size):
    """Return bytes first..last of the url, with retries."""
    for attempt in range(TRIES):
        try:
            request = urllib.request.Request(url, headers={"Range": f"bytes={first}-{last}"})
            with urllib.request.urlopen(request, timeout=120) as answer:  # nosec B310 (fixed https URLs)
                found = answer.headers.get("Content-Range", "")
                if answer.status == 206 and found != f"bytes {first}-{last}/{size}":
                    raise SystemExit(f"[fetch] the remote file has changed: {found}")
                data = answer.read() if answer.status == 206 else b""
            if len(data) == last - first + 1:
                return data
            print(f"[fetch] short answer (HTTP {answer.status})", flush=True)
        except (OSError, http.client.HTTPException) as err:
            print(f"[fetch] {err}", flush=True)
        time.sleep(min(60, 5 * (attempt + 1)))
    raise SystemExit("[fetch] the server kept failing; run the script again to resume")


def fetch(url, path, size):
    """Download a file of known size in blocks; a list of finished blocks allows to resume."""
    part = path.with_name(path.name + ".part")
    listed = path.with_name(path.name + ".blocks")
    part.touch()
    done = {int(line) for line in listed.read_text().split()} if listed.exists() else set()
    starts = [first for first in range(0, size, BLOCK) if first not in done]
    with open(part, "r+b") as out, open(listed, "a", encoding="ascii") as log, \
            concurrent.futures.ThreadPoolExecutor(THREADS) as pool:
        jobs = {pool.submit(fetch_block, url, first, min(first + BLOCK, size) - 1, size): first
                for first in starts}
        for count, job in enumerate(concurrent.futures.as_completed(jobs), len(done) + 1):
            first = jobs.pop(job)
            out.seek(first)
            out.write(job.result())
            out.flush()
            log.write(f"{first}\n")
            log.flush()
            if count % 5 == 0:
                print(f"[fetch] {path.name}: {min(1, count * BLOCK / size):.0%}", flush=True)
    if part.stat().st_size != size:
        raise SystemExit(f"[fetch] {part} has a wrong size; delete it and start again")
    part.rename(path)
    listed.unlink()


def fetch_truth(url, path):
    """Download a small text file of the authors and check that it is a trajectory."""
    with urllib.request.urlopen(url, timeout=120) as answer:  # nosec B310
        text = answer.read()
    if len(text.split(b"\n", 1)[0].split()) != 8:
        raise SystemExit(f"[fetch] unexpected content for {path.name}")
    path.write_bytes(text)


def main():
    """Download the files that are not there yet."""
    if len(sys.argv) < 2 or not set(sys.argv[2:]) <= set(FILES):
        raise SystemExit(__doc__)
    data = pathlib.Path(sys.argv[1])
    data.mkdir(parents=True, exist_ok=True)
    for name in sys.argv[2:] or ["utbm_3"]:
        for file, url, size in FILES[name]:
            if (data / file).exists():
                continue
            if size is None:
                fetch_truth(url, data / file)
            else:
                fetch(url, data / file, size)
        print(f"[fetch] {name}: complete", flush=True)


if __name__ == "__main__":
    main()
