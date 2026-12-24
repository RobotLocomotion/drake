import json
import unittest

from tools.release_engineering import release_staging as mut

BASE = "https://jenkins.example"
SHA = "a" * 40


class FakeJenkins:
    """Records requests and answers them like the Jenkins API would."""

    def __init__(
        self,
        *,
        wrong_params_for=(),
        fail_trigger_for=(),
        cancel_queue_for=(),
        waits_before_start=1,
    ):
        self.calls = []
        self.wrong_params_for = set(wrong_params_for)
        self.fail_trigger_for = set(fail_trigger_for)
        self.cancel_queue_for = set(cancel_queue_for)
        self.waits_before_start = waits_before_start
        self.queue = {}  # queue id -> [job, polls]
        self.builds = {}  # (job, number) -> {"params":..., "polls": n}
        self.next_queue = 100
        self.next_build = 7
        self.stopped = []
        self.statuses = {}  # (job, number) -> list of (building, result)
        self.running_jobs = set()
        self.history = {}  # (job, number) -> (building, result, params)

    def __call__(self, method, url, data=None, headers=None):
        self.calls.append((method, url, data, dict(headers or {})))
        path = url[len(BASE) + 1 :] if url.startswith(BASE) else url
        if method == "POST" and path.endswith("/build"):
            job = path.split("/")[1]
            if job in self.fail_trigger_for:
                return 403, {}, ""
            qid = self.next_queue
            self.next_queue += 1
            self.queue[qid] = [job, 0, {}]
            return 201, {"Location": f"{BASE}/queue/item/{qid}/"}, ""
        if method == "GET" and path.endswith(
            "/api/json?tree=lastBuild[building]"
        ):
            job = path.split("/")[1]
            building = job in self.running_jobs
            return 200, {}, json.dumps({"lastBuild": {"building": building}})
        if method == "POST" and path.endswith("/buildWithParameters"):
            job = path.split("/")[1]
            if job in self.fail_trigger_for:
                return 403, {}, ""
            qid = self.next_queue
            self.next_queue += 1
            self.queue[qid] = [job, 0, dict(data)]
            return 201, {"Location": f"{BASE}/queue/item/{qid}/"}, ""
        if method == "GET" and path.startswith("queue/item/"):
            qid = int(path.split("/")[2])
            job, polls, params = self.queue[qid]
            if job in self.cancel_queue_for:
                return 200, {}, json.dumps({"cancelled": True})
            self.queue[qid][1] += 1
            if polls < self.waits_before_start:
                return 200, {}, json.dumps({"why": "In the quiet period"})
            if "number" not in self.queue[qid][2]:
                number = self.next_build
                self.next_build += 1
                if job in self.wrong_params_for:
                    params = dict(
                        params, release_version="v" + params["release_version"]
                    )
                self.builds[(job, number)] = params
                self.queue[qid][2] = dict(self.queue[qid][2], number=number)
            number = self.queue[qid][2]["number"]
            return 200, {}, json.dumps({"executable": {"number": number}})
        if method == "POST" and path.startswith("queue/cancelItem"):
            return 302, {}, ""
        if method == "GET" and "/api/json?tree=actions" in path:
            _, job, number = path.split("/")[:3]
            params = self.builds[(job, int(number))]
            return (
                200,
                {},
                json.dumps(
                    {
                        "actions": [
                            {},
                            {
                                "parameters": [
                                    {"name": k, "value": v}
                                    for k, v in params.items()
                                    if k in ("sha1", "release_version")
                                ]
                            },
                        ]
                    }
                ),
            )
        if method == "GET" and "/api/json?tree=building,result" in path:
            _, job, number = path.split("/")[:3]
            seq = self.statuses[(job, int(number))]
            building, result = seq.pop(0) if len(seq) > 1 else seq[0]
            return 200, {}, json.dumps({"building": building, "result": result})
        if method == "GET" and "/api/json?tree=builds[" in path:
            job = path.split("/")[1]
            builds = [
                {
                    "number": number,
                    "building": building,
                    "result": result,
                    "actions": [
                        {},
                        {
                            "parameters": [
                                {"name": k, "value": v}
                                for k, v in params.items()
                            ]
                        },
                    ],
                }
                for (j, number), (building, result, params) in sorted(
                    self.history.items(), reverse=True
                )
                if j == job
            ]
            return 200, {}, json.dumps({"builds": builds})
        if method == "POST" and path.endswith("/stop"):
            _, job, number = path.split("/")[:3]
            self.stopped.append((job, int(number)))
            return 302, {}, ""
        raise AssertionError(f"Unexpected request {method} {url}")


def _client(fake):
    return mut.Jenkins(
        BASE,
        credentials="user:secret-token",
        request=fake,
        sleep=lambda s: None,
    )


class TestLaunch(unittest.TestCase):
    def test_success(self):
        fake = FakeJenkins()
        builds = mut.launch(
            _client(fake), ["job-a", "job-b"], SHA, "1.2.0", log=lambda x: None
        )
        self.assertEqual(builds, [("job-a", 7), ("job-b", 8)])
        triggers = [
            c for c in fake.calls if c[1].endswith("buildWithParameters")
        ]
        self.assertEqual(len(triggers), 2)
        for method, url, data, headers in triggers:
            self.assertEqual(method, "POST")
            self.assertEqual(data, {"sha1": SHA, "release_version": "1.2.0"})
            self.assertTrue(headers["Authorization"].startswith("Basic "))
            # The raw token is never sent in the clear (only base64'd).
            self.assertNotIn("secret-token", headers["Authorization"])
        self.assertEqual(fake.stopped, [])

    def test_wrong_parameters_stops_everything(self):
        fake = FakeJenkins(wrong_params_for={"job-b"})
        with self.assertRaisesRegex(mut.LaunchError, "wrong parameters"):
            mut.launch(
                _client(fake),
                ["job-a", "job-b", "job-c"],
                SHA,
                "1.2.0",
                log=lambda x: None,
            )
        # Both started builds were stopped; job-c was never started.
        self.assertEqual(sorted(fake.stopped), [("job-a", 7), ("job-b", 8)])
        self.assertFalse(any("job-c" in c[1] for c in fake.calls))

    def test_trigger_failure_stops_earlier_builds(self):
        fake = FakeJenkins(fail_trigger_for={"job-b"})
        with self.assertRaisesRegex(mut.LaunchError, "HTTP 403"):
            mut.launch(
                _client(fake),
                ["job-a", "job-b"],
                SHA,
                "1.2.0",
                log=lambda x: None,
            )
        self.assertEqual(fake.stopped, [("job-a", 7)])

    def test_cancelled_queue_item(self):
        fake = FakeJenkins(cancel_queue_for={"job-a"})
        with self.assertRaisesRegex(mut.LaunchError, "cancelled"):
            mut.launch(
                _client(fake), ["job-a"], SHA, "1.2.0", log=lambda x: None
            )
        self.assertTrue(
            any("queue/cancelItem?id=100" in c[1] for c in fake.calls)
        )

    def test_error_messages_never_contain_the_token(self):
        fake = FakeJenkins(fail_trigger_for={"job-a"})
        with self.assertRaises(mut.LaunchError) as cm:
            mut.launch(
                _client(fake), ["job-a"], SHA, "1.2.0", log=lambda x: None
            )
        self.assertNotIn("secret-token", str(cm.exception))


class TestParameterless(unittest.TestCase):
    def test_build_now(self):
        fake = FakeJenkins()
        number = mut.launch_parameterless(_client(fake), "docs")
        self.assertEqual(number, 7)
        posts = [c for c in fake.calls if c[0] == "POST"]
        self.assertEqual(len(posts), 1)
        self.assertTrue(posts[0][1].endswith("/job/docs/build"))
        self.assertIsNone(posts[0][2])

    def test_build_now_cancelled(self):
        fake = FakeJenkins(cancel_queue_for={"docs"})
        with self.assertRaisesRegex(mut.LaunchError, "cancelled"):
            mut.launch_parameterless(_client(fake), "docs")
        self.assertTrue(
            any("queue/cancelItem?id=100" in c[1] for c in fake.calls)
        )

    def test_is_building(self):
        fake = FakeJenkins()
        fake.running_jobs.add("docs")
        client = mut.Jenkins(BASE, request=fake)
        self.assertTrue(client.is_building("docs"))
        self.assertFalse(client.is_building("mirror"))


class TestCredentials(unittest.TestCase):
    def test_read(self):
        import os
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "token")
            self.assertIsNone(mut.read_credentials(path))
            with open(path, "w") as f:
                f.write("no-colon\n")
            self.assertIsNone(mut.read_credentials(path))
            with open(path, "w") as f:
                f.write("user:tok\n")
            self.assertEqual(mut.read_credentials(path), "user:tok")


class TestWaitAll(unittest.TestCase):
    def test_results(self):
        fake = FakeJenkins()
        fake.statuses[("job-a", 7)] = [(True, None), (False, "SUCCESS")]
        fake.statuses[("job-b", 8)] = [
            (True, None),
            (True, None),
            (False, "FAILURE"),
        ]
        sleeps = []
        client = mut.Jenkins(BASE, request=fake, sleep=sleeps.append)
        results = mut.wait_all(
            client, [("job-a", 7), ("job-b", 8)], poll_s=300, log=lambda x: None
        )
        self.assertEqual(
            results, {("job-a", 7): "SUCCESS", ("job-b", 8): "FAILURE"}
        )
        self.assertEqual(sleeps, [300, 300])


class TestFindRerun(unittest.TestCase):
    def test_find_rerun(self):
        fake = FakeJenkins()
        good = {"sha1": SHA, "release_version": "1.2.0"}
        other = {"sha1": SHA, "release_version": "1.1.0"}
        fake.history[("job-a", 7)] = (False, "FAILURE", good)
        fake.history[("job-a", 8)] = (False, "FAILURE", good)
        fake.history[("job-a", 9)] = (False, "SUCCESS", good)
        fake.history[("job-a", 10)] = (False, "SUCCESS", other)
        fake.history[("job-b", 3)] = (False, "FAILURE", good)
        fake.history[("job-c", 4)] = (False, "FAILURE", good)
        fake.history[("job-c", 5)] = (True, None, good)
        client = _client(fake)
        # The newest matching later build wins; other versions don't count.
        self.assertEqual(
            mut.find_rerun(client, "job-a", 7, good), (9, False, "SUCCESS")
        )
        # No re-run at all.
        self.assertIsNone(mut.find_rerun(client, "job-b", 3, good))
        # A re-run that is still going.
        self.assertEqual(
            mut.find_rerun(client, "job-c", 4, good), (5, True, None)
        )


class TestClient(unittest.TestCase):
    def test_anonymous_has_no_auth_header(self):
        fake = FakeJenkins()
        fake.statuses[("job-a", 7)] = [(False, "SUCCESS")]
        mut.Jenkins(BASE, request=fake).build_status("job-a", 7)
        self.assertNotIn("Authorization", fake.calls[0][3])

    def test_build_url(self):
        self.assertEqual(mut.build_url(BASE + "/", "j", 3), f"{BASE}/job/j/3/")
