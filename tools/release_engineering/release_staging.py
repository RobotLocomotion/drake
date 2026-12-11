"""Launching and monitoring the release staging builds on Jenkins.

All HTTP goes through a single `request` function, which tests replace with a
fake, so the launch logic is unit tested without a Jenkins server.
"""

import base64
import json
import time
import urllib.error
import urllib.parse
import urllib.request


class LaunchError(RuntimeError):
    pass


def _urllib_request(method, url, data=None, headers=None):
    """Performs one HTTP request. Returns (status, headers, body_text).
    Redirects are not followed (Jenkins answers some POSTs with a 302)."""

    class _NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *args, **kwargs):
            return None

    body = None
    if data is not None:
        body = urllib.parse.urlencode(data).encode("utf-8")
    request = urllib.request.Request(
        url, data=body, headers=headers or {}, method=method
    )
    opener = urllib.request.build_opener(_NoRedirect)
    try:
        with opener.open(request, timeout=60) as f:
            return f.status, dict(f.headers), f.read().decode("utf-8")
    except urllib.error.HTTPError as e:
        return e.code, dict(e.headers or {}), ""


class Jenkins:
    """A minimal Jenkins API client.

    `credentials` is the "<user>:<api token>" string, or None for anonymous
    (read-only) access. It is only ever placed in the Authorization header.
    """

    def __init__(
        self, base_url, credentials=None, request=None, sleep=time.sleep
    ):
        self._base = base_url.rstrip("/")
        self._headers = {}
        if credentials is not None:
            token = base64.b64encode(credentials.encode("utf-8")).decode()
            self._headers["Authorization"] = f"Basic {token}"
        self._request = request or _urllib_request
        self.sleep = sleep

    def _url(self, path):
        return path if path.startswith("http") else f"{self._base}/{path}"

    def get_json(self, path):
        status, _, body = self._request(
            "GET", self._url(path), headers=self._headers
        )
        if status != 200:
            raise LaunchError(f"GET {path} answered HTTP {status}")
        return json.loads(body)

    def post(self, path, data=None):
        return self._request(
            "POST", self._url(path), data=data, headers=self._headers
        )

    def _start(self, job, path, data):
        status, headers, _ = self.post(path, data=data)
        location = {k.lower(): v for k, v in headers.items()}.get("location")
        if status != 201 or not location:
            raise LaunchError(f"Starting {job} answered HTTP {status}")
        return location.rstrip("/") + "/"

    def trigger(self, job, params):
        """Starts `job` with `params`. Returns the queue item URL."""
        return self._start(job, f"job/{job}/buildWithParameters", params)

    def build_now(self, job):
        """Starts `job`, which takes no parameters ("Build now"). Returns the
        queue item URL."""
        return self._start(job, f"job/{job}/build", None)

    def is_building(self, job):
        """Returns whether the job's most recent build is still running."""
        data = self.get_json(f"job/{job}/api/json?tree=lastBuild[building]")
        return bool((data.get("lastBuild") or {}).get("building"))

    def wait_for_build(self, queue_url, timeout_s=900, poll_s=5):
        """Follows a queue item until it becomes a build. Returns the build
        number."""
        waited = 0
        while True:
            item = self.get_json(f"{queue_url}api/json")
            if item.get("cancelled"):
                raise LaunchError(f"Queue item {queue_url} was cancelled")
            executable = item.get("executable")
            if executable:
                return executable["number"]
            if waited >= timeout_s:
                raise LaunchError(
                    f"Queue item {queue_url} did not start a build within "
                    f"{timeout_s} seconds ({item.get('why')})"
                )
            self.sleep(poll_s)
            waited += poll_s

    def cancel_queue_item(self, queue_url):
        item_id = queue_url.rstrip("/").rsplit("/", 1)[-1]
        self.post(f"queue/cancelItem?id={item_id}")

    def build_parameters(self, job, number):
        data = self.get_json(
            f"job/{job}/{number}/api/json?tree=actions[parameters[name,value]]"
        )
        return {
            p["name"]: p["value"]
            for action in data.get("actions", [])
            if action and "parameters" in action
            for p in action["parameters"]
        }

    def build_status(self, job, number):
        """Returns (building, result)."""
        data = self.get_json(
            f"job/{job}/{number}/api/json?tree=building,result"
        )
        return data["building"], data["result"]

    def later_builds(self, job, after):
        """Returns [(number, building, result, params)] for the job's recent
        builds numbered above `after`, newest first."""
        data = self.get_json(
            f"job/{job}/api/json?tree=builds[number,building,result,"
            "actions[parameters[name,value]]]"
        )
        out = []
        for b in data.get("builds", []):
            if b["number"] <= after:
                continue
            params = {
                p["name"]: p["value"]
                for action in b.get("actions", [])
                if action and "parameters" in action
                for p in action["parameters"]
            }
            out.append((b["number"], b["building"], b["result"], params))
        return sorted(out, reverse=True)

    def stop(self, job, number):
        status, _, _ = self.post(f"job/{job}/{number}/stop")
        return status < 400


def read_credentials(path):
    """Returns the "<user>:<token>" credentials from the file at `path`, or
    None if it is missing or malformed. Never prints them."""
    try:
        with open(path, encoding="utf-8") as f:
            credentials = f.read().strip()
    except OSError:
        return None
    return credentials if ":" in credentials else None


def build_url(base_url, job, number):
    return f"{base_url.rstrip('/')}/job/{job}/{number}/"


def launch(jenkins, jobs, sha, version, log=print):
    """Starts each job with sha1=`sha` and release_version=`version`, and
    confirms each build received exactly those parameters. Returns a list of
    (job, build_number). On any failure, stops (or dequeues) everything this
    call started, then raises LaunchError."""
    params = {"sha1": sha, "release_version": version}
    started = []  # (job, number)
    try:
        for job in jobs:
            queue_url = jenkins.trigger(job, params)
            try:
                number = jenkins.wait_for_build(queue_url)
            except LaunchError:
                jenkins.cancel_queue_item(queue_url)
                raise
            started.append((job, number))
            actual = jenkins.build_parameters(job, number)
            wrong = {
                k: actual.get(k)
                for k, v in params.items()
                if actual.get(k) != v
            }
            if wrong:
                raise LaunchError(
                    f"{job} #{number} received wrong parameters: {wrong}"
                )
            log(f"  started {job} #{number}")
    except LaunchError as e:
        for job, number in started:
            ok = jenkins.stop(job, number)
            log(f"  stopped {job} #{number}" + ("" if ok else " (FAILED)"))
        raise LaunchError(
            f"{e}; stopped the {len(started)} build(s) this run had started"
        ) from e
    return started


def launch_parameterless(jenkins, job):
    """Starts a job that takes no parameters and returns its build number.
    If the queued item never becomes a build, removes it from the queue and
    raises LaunchError."""
    queue_url = jenkins.build_now(job)
    try:
        return jenkins.wait_for_build(queue_url)
    except LaunchError:
        jenkins.cancel_queue_item(queue_url)
        raise


def wait_all(jenkins, builds, poll_s=300, log=print):
    """Polls the given (job, number) builds until none is building. Returns
    {(job, number): result}."""
    results = {}
    while True:
        pending = 0
        for job, number in builds:
            if (job, number) in results:
                continue
            building, result = jenkins.build_status(job, number)
            if building:
                pending += 1
            else:
                results[(job, number)] = result
                log(f"  {job} #{number}: {result}")
        if not pending:
            return results
        log(f"  ... {pending} still building; checking again in {poll_s}s")
        jenkins.sleep(poll_s)


def find_rerun(jenkins, job, number, params):
    """Returns (number, building, result) of the newest later build of `job`
    with the same `params` (e.g., a re-run with --jobs), or None."""
    for later, building, result, actual in jenkins.later_builds(job, number):
        if all(actual.get(k) == v for k, v in params.items()):
            return later, building, result
    return None
