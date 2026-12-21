from collections.abc import Callable
import hashlib
import json
import logging
import os
from pathlib import Path
import pickle
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
import urllib.parse

from python import runfiles

EXPECTED_BAZELISK = "1.30.0"
EXPECTED_KCOV = "43+dfsg-1"


def _is_ubuntu_distro(codename: str) -> bool:
    if sys.platform == "darwin":
        return False
    return platform.freedesktop_os_release()["VERSION_CODENAME"] == codename


class InstallPrereqsActor:
    def __init__(self, *, test_case, tree="source_tree"):
        self._test_case = test_case
        assert tree in ["source_tree", "install_tree"]
        self._tree = tree

        # Create a scratch directory for ourselves.
        test_tmpdir = Path(os.environ["TEST_TMPDIR"])
        self._temp_dir_object = tempfile.TemporaryDirectory(dir=test_tmpdir)
        base = Path(self._temp_dir_object.name)

        # Create `source`, which will contain install_prereqs and its helper
        # files. (We can't run it directly from runfiles, because it writes
        # back into the source tree in some cases and we don't want pollution
        # across putatively independent test cases.)
        self._source = base / "source"
        self._source.mkdir()
        self._script = self._set_up_source()

        # Stub out 'urllib' to not actually download anything. Instead, return
        # an empty payload, no matter the URL.
        self._pythonpath = base / "pythonpath"
        stub_urllib = self._pythonpath / "urllib"
        stub_urllib.mkdir(parents=True)
        (stub_urllib / "__init__.py").write_text("", encoding="utf-8")
        (stub_urllib / "parse.py").symlink_to(urllib.parse.__file__)
        (stub_urllib / "request.py").write_text(
            textwrap.dedent("""
            import io
            def urlopen(*, url, timeout):
                return io.BytesIO(b"")
        """),
            encoding="utf-8",
        )

        # Create `cwd`, which will be the (empty) current working directory
        # while running install_prereqs.
        self._cwd = base / "cwd"
        self._cwd.mkdir()

        # Create `path` which will be the only directory on the $PATH.
        self._path = base / "path"
        self._path.mkdir()

        # Create `io` which will be used by stubby to communicate with us.
        self._io = base / "io"
        self._io.mkdir()

        # Create a stub program that inter-operates with expect_call() to mock
        # up subprocess calls made by install_prereqs. The protocol is that
        # stubby writes its argv.pkl and then waits for a result.pkl response,
        # and expect_call() waits for argv.pkl and then writes the result.pkl.
        # Each one deletes the file after reading it (in case there's more than
        # one subprocess call in a row).
        #
        # N.B. We are using the host OS interpreter (/usr/bin/python3), even on
        # macOS where that's a very old version Python. Still, it's sufficient
        # for this small stub. Using `sys.executable` encountered inexplicable
        # problems in CI.
        self._stubby = self._path / ".stubby"
        self._stubby.write_text(
            encoding="utf-8",
            data=textwrap.dedent(f"""\
            #!/usr/bin/python3
            import sys
            # We only want stdlib paths; remove Bazel paths.
            sys.path[:] = [x for x in sys.path if "/execroot/" not in x]
            import pathlib, pickle, time
            io = pathlib.Path("{self._io}")
            (io / "argv.pkl").write_bytes(pickle.dumps(sys.argv))
            for _ in range(100):
              try:
                result = pickle.loads((io / "result.pkl").read_bytes())
                break
              except Exception:
                time.sleep(0.1)
            else:
              raise TimeoutError()
            (io / "result.pkl").unlink()
            sys.stdout.write(result["stdout"])
            sys.stdout.flush()
            sys.exit(result["returncode"])
            """),
        )
        self._stubby.chmod(0o777)

        # Establish the allowed list of commands the DUT can run.
        # Tests can use add_to_path() and remove_from_path() to fine-tune this.
        allowed = [
            "bazel",
            "dpkg",
            "dpkg-query",
            "locale",
            "sudo",
        ]
        for program in allowed:
            self.add_to_path(program)

        # Don't launch anything until the caller does start().
        self._process = None
        self.returncode = None
        self.stdout = None

        # Track whether the setup program has performed these action(s) yet.
        self.did_apt_update = False

        # The list of currently-installed packages to report to install_prereqs;
        # a mapping of name => version number.
        self.installed_packages = {}

        # The list of currently-generated locales to report to install_prereqs.
        self.locales = []

    def _set_up_source(self) -> Path:
        """Prepares a source-tree-like or install-tree-like writable temporary
        directory that contains the install_prereqs script and its data
        dependencies. The self._tree mode is used to select either "source_tree"
        or "install_tree".

        This used by our __init__ function to populate the empty self._source
        directory with the necessary files.

        Returns the path to install_prereqs inside self._source.
        """
        assert self._source.exists()
        assert len(list(self._source.iterdir())) == 0
        assert self._tree in ["source_tree", "install_tree"]
        manifest = runfiles.Create()

        if self._tree == "source_tree":
            install_prereqs = Path(
                manifest.Rlocation("drake/setup/install_prereqs.py")
            )
            # When running install_prereqs from the source tree, all of the
            # platform-specific data files are available, and the directory
            # the script resides in a directory named "setup".
            setup = self._source / "setup"
            setup.mkdir()
            result = self._source / "setup/install_prereqs.py"
            result.symlink_to(install_prereqs)
            for distro in ("mac", "ubuntu"):
                old_distro_dir = install_prereqs.parent / distro
                new_distro_dir = setup / distro
                new_distro_dir.mkdir()
                for path in old_distro_dir.iterdir():
                    if path.suffix not in (".json", ".txt"):
                        continue
                    shutil.copy(path, new_distro_dir / path.name)
                if distro == "ubuntu":
                    # Replace checksums with dummies.
                    json_filename = new_distro_dir / "packages.json"
                    data = json.loads(json_filename.read_text(encoding="utf-8"))
                    for item in data:
                        if "sha256" in item:
                            item["sha256"] = hashlib.sha256().hexdigest()
                    json_filename.write_text(json.dumps(data), encoding="utf-8")
            return result
        else:
            assert self._tree == "install_tree"
            installer = Path(manifest.Rlocation("drake/setup/installer"))
            # When running install_prereqs from the install tree, only a subset
            # of platform-specific data files are available, as governed by our
            # `installer` script.
            subprocess.check_call([installer, self._source])
            return self._source / "share/drake/setup/install_prereqs.py"

    def source(self) -> Path:
        """Returns the root of the mocked-up source tree."""
        return self._source

    def add_to_path(self, program: str):
        (self._path / program).symlink_to(self._stubby)

    def remove_from_path(self, program: str):
        (self._path / program).unlink()

    def start(self, *, args):
        """Launches install_prereqs as a subprocess, with the given `args`.
        Returns `self` to allow easy chaining. Test cases should call `finish()`
        to wait for the finished process to complete.
        """
        assert self._process is None
        logging.info(f"Running install_prereqs with {args} ...")
        full_args = [sys.executable, self._script] + args
        env = {
            "PATH": str(self._path),
            "PYTHONPATH": str(self._pythonpath),
        }
        self._process = subprocess.Popen(
            args=full_args,
            cwd=self._cwd,
            encoding="utf-8",
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        return self

    def finish(self):
        """Waits for the install_prereqs subprocess started by `start()` to
        finish. Does NOT fail on a non-zero returncode; test cases should check
        the saved returncode explicitly.
        """
        assert self._process is not None
        try:
            self._process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            logging.warning("install_prereqs timeout expired")
            self._process.terminate()
        self._process.wait()
        self.stdout = self._process.stdout.read()
        for line in self.stdout.splitlines():
            logging.info(f" [stdout] {line}")
        self.returncode = self._process.returncode

    def expect_call(
        self,
        expected_argv: list[str],
        *,
        stdout: str | Callable[[list[str]], str] = "",
        returncode: int = 0,
    ) -> list[str]:
        """Between `start()` and `finish()`, waits for install_prereqs to call
        out to a subprocess and mocks up the effects of that call.

        The expected command line is given by `expected_argv`; the first element
        is the command name. The actual arguments passed by install_prereqs must
        match `expected_argv` with one exception: if the last item is "...",
        then only the arguments prior to that must match.

        The mocked call will print the given `stdout` content, which can either
        be a `str` or a callable that is given the argv and returns a `str`.

        The mocked call will exit with the given `returncode`.

        This method returns the mocked call's actual argv.
        """
        # Print now in case we get stuck.
        description = expected_argv[0]
        if description == "sudo" and expected_argv[1][0] != "-":
            description = " ".join(expected_argv[:2])
        logging.info(f"Waiting for subprocess call to {description} ...")

        # Wait for the "stubby" subprocess to dump its argv.
        for _ in range(100):
            self._process.poll()
            if self._process.returncode is not None:
                self.finish()
                self._test_case.fail("install_prereqs terminated unexpectedly")
            try:
                actual_argv = pickle.loads((self._io / "argv.pkl").read_bytes())
                break
            except Exception:
                time.sleep(0.1)
        else:
            raise TimeoutError()
        (self._io / "argv.pkl").unlink()

        # Compute stdout now, if necessary.
        if callable(stdout):
            stdout = stdout(actual_argv)

        # Tell stubby what to do.
        result = dict(
            stdout=stdout,
            returncode=returncode,
        )
        (self._io / "result.pkl").write_bytes(pickle.dumps(result))

        # Strip the useless directory name off of the actual command.
        actual_argv[0] = actual_argv[0].split("/")[-1]

        # Validate the called program and its arguments.
        if expected_argv[-1] == "...":
            expected_prefix = expected_argv[:-1]
            actual_prefix = actual_argv[: len(expected_prefix)]
            self._test_case.assertEqual(actual_prefix, expected_prefix)
        else:
            self._test_case.assertEqual(actual_argv, expected_argv)

        return actual_argv

    def expect_dpkg_query(self, *, default_version=None):
        def _reply(argv):
            stdout = ""
            for arg in argv[1:]:
                if arg.startswith("-"):
                    # Skip over flags.
                    continue
                version = self.installed_packages.get(arg, default_version)
                if version is not None:
                    stdout += f"{arg} ii {version}\n"
            return stdout

        self.expect_call(["dpkg-query", "--show", "..."], stdout=_reply)

    def expect_sudo_check(self):
        self.expect_call(["sudo", "-n", "/bin/true"])

    def expect_apt_update_if_not_yet_updated(self):
        if self.did_apt_update:
            return
        self.expect_sudo_check()
        self.expect_call(["sudo", "apt-get", "update"])
        self.did_apt_update = True

    def expect_apt_install(self):
        self.expect_apt_update_if_not_yet_updated()
        # Downloads first
        self.expect_sudo_check()
        self.expect_call(
            [
                "sudo",
                "apt-get",
                "install",
                "--no-install-recommends",
                "--yes",
                "--download-only",
                "...",
            ]
        )
        # Then runs real install
        self.expect_sudo_check()
        argv = self.expect_call(
            ["sudo", "apt-get", "install", "--no-install-recommends", "..."]
        )
        package_names = [arg for arg in argv[3:] if not arg.startswith("-")]
        return package_names

    def expect_locale_query(self):
        stdout = ""
        for x in self.locales:
            stdout += f"{x}\n"
        self.expect_call(["locale", "-a"], stdout=stdout)

    def expect_locale_gen(self):
        self.expect_sudo_check()
        self.expect_call(["sudo", "locale-gen", "en_US.UTF-8"])


class InstallPrereqsTest(unittest.TestCase):
    def setUp(self):
        self.maxDiff = None
        logging.info(f"\n\n=== Running {self.id()} === ")

        # In the test cases below, we'll check that prereqs flavors install a
        # plausible number of packages as a cross-check that the setup code is
        # probably correct, without overly coupling the test cases to the
        # specific package names of our dependencies.
        self._min_num_apt_packages = {
            "binary": 10,
            "build": 35,
            "developer": 70,
        }

    def test_help(self):
        for tree in ["source_tree", "install_tree"]:
            if tree == "install_tree" and sys.platform == "darwin":
                # TODO(jwnimmer-tri) Implement --help for macOS binary, as part
                # of porting it to use Python.
                continue
            with self.subTest(tree=tree):
                dut = InstallPrereqsActor(test_case=self, tree=tree)
                dut.start(args=["--help"]).finish()
                self.assertRegex(dut.stdout, "usage: install_prereqs")
                self.assertEqual(dut.returncode, 0)

    def test_user_environment_only(self):
        dut = InstallPrereqsActor(test_case=self)
        dut.start(args=["--user-environment-only"]).finish()
        self.assertRegex(dut.stdout, "Writing.*gen/python_version.txt")
        self.assertRegex(dut.stdout, "Writing.*gen/environment.bazelrc")
        self.assertTrue((dut.source() / "gen/python_version.txt").exists())
        self.assertTrue((dut.source() / "gen/environment.bazelrc").exists())
        self.assertEqual(dut.returncode, 0)

    @unittest.skipIf(sys.platform == "darwin", "Ubuntu only")
    def test_ubuntu_binary(self):
        for already_installed in [False, True]:
            for yes in [False, True]:
                verbose = yes  # We want to cover -y and --verbose both being
                # on/off, but we don't need the full permutation.
                kwargs = dict(
                    already_installed=already_installed,
                    yes=yes,
                    verbose=verbose,
                )
                with self.subTest(**kwargs):
                    self._check_ubuntu_binary(**kwargs)

    def _check_ubuntu_binary(
        self, *, already_installed: bool, yes: bool, verbose: bool
    ):
        dut = InstallPrereqsActor(test_case=self, tree="install_tree")
        dut.start(
            args=((["-y"] if yes else []) + (["--verbose"] if verbose else []))
        )

        # The DUT asks what's already installed.
        if already_installed:
            self.installed_packages = {
                "build-essential": "0",
                "python3": "0",
            }
        dut.expect_dpkg_query()

        # The DUT will install any missing packages.
        num_packages = len(dut.expect_apt_install())
        self.assertGreaterEqual(
            num_packages, self._min_num_apt_packages["binary"]
        )
        self.assertLess(num_packages, self._min_num_apt_packages["build"])

        # Nothing else should happen.
        dut.finish()
        self.assertEqual(dut.returncode, 0)

        # Cross-check our -y request vs the actual commands run. The [^-] avoids
        # matching the --download-only line.
        if yes:
            self.assertRegex(dut.stdout, "apt-get install.*--yes [^-]")
        else:
            self.assertNotIn("--yes [^-]", dut.stdout)

    @unittest.skipIf(sys.platform == "darwin", "Ubuntu only")
    def test_ubuntu_build_bootstrap(self):
        """Checks build-only prereqs with nothing installed yet."""
        dut = InstallPrereqsActor(test_case=self)
        dut.start(args=["-y"])

        # The DUT should install many Ubuntu packages (after confirming that
        # they are missing).
        dut.expect_dpkg_query()
        num_packages = len(dut.expect_apt_install())
        self.assertTrue(dut.did_apt_update)
        self.assertGreaterEqual(
            num_packages, self._min_num_apt_packages["build"]
        )
        self.assertLess(num_packages, self._min_num_apt_packages["developer"])

        dut.finish()
        self.assertEqual(dut.returncode, 0)

    @staticmethod
    def _extract_debian_package_names_from_paths(paths: set[str]):
        """Given a set of filenames, e.g., {"/path/to/foo_arch.deb"}, returns
        the set of package names, e.g., {"foo"}."""
        filenames = sorted([x.split("/")[-1] for x in paths])
        return {re.split("[-_]", x)[0] for x in filenames}

    def test_developer_bootstrap(self):
        """Checks --developer with nothing installed yet."""
        dut = InstallPrereqsActor(test_case=self)
        dut.start(args=["--developer", "-y"])

        if sys.platform != "darwin":
            # The DUT should install many Ubuntu packages (after confirming
            # that they are missing).
            dut.expect_dpkg_query()
            num_packages = len(dut.expect_apt_install())
            self.assertTrue(dut.did_apt_update)
            self.assertGreaterEqual(
                num_packages, self._min_num_apt_packages["developer"]
            )
            # The DUT should install bazelisk and maybe kcov (after confirming
            # that they are missing).
            dut.expect_dpkg_query()
            paths = dut.expect_apt_install()
            names = self._extract_debian_package_names_from_paths(paths)
            self.assertIn(names, ({"bazelisk"}, {"bazelisk", "kcov"}))
            if _is_ubuntu_distro("noble"):
                # The DUT should check if GCC 14 is installed (it's not).
                dut.expect_dpkg_query()
            # The DUT should check locales and then generate what's missing.
            dut.expect_locale_query()
            dut.expect_locale_gen()

        # The DUT prefetches bazel.
        dut.expect_call(["bazel", "version"])

        dut.finish()
        self._check_developer_stdout_and_source_results(dut=dut)
        self.assertEqual(dut.returncode, 0)

    def _check_developer_stdout_and_source_results(self, *, dut):
        """Checks that the --developer expected stdout and files exist."""
        self.assertRegex(dut.stdout, "Writing.*gen/python_version.txt")
        self.assertRegex(dut.stdout, "Writing.*gen/environment.bazelrc")
        self.assertRegex(dut.stdout, "Pre-fetching bazel")
        self.assertTrue((dut.source() / "gen/python_version.txt").exists())
        self.assertTrue((dut.source() / "gen/environment.bazelrc").exists())

    def test_developer_bump(self):
        """Checks --developer with some things already installed, but at too-old
        versions in some cases."""
        dut = InstallPrereqsActor(test_case=self)
        dut.installed_packages = {
            "valgrind": "999",
            "bazelisk": "0.0.0",
            "kcov": EXPECTED_KCOV,
            "libgcc-14-dev": "14.x.x",
            # N.B. No "libstdc++-14-dev" nor "libgfortran-14-dev".
        }
        dut.locales = ["fr_FR.utf8"]
        dut.start(args=["--developer", "-y"])

        if sys.platform != "darwin":
            # The DUT should install many Ubuntu packages (after confirming
            # that they are missing), but not "valgrind" because it reported
            # as already installed.
            dut.expect_dpkg_query()
            package_names = dut.expect_apt_install()
            self.assertTrue(dut.did_apt_update)
            self.assertGreaterEqual(
                len(package_names), self._min_num_apt_packages["developer"]
            )
            self.assertNotIn("valgrind", package_names)
            # The DUT should install bazelisk (after confirming the current
            # version is too old).
            dut.expect_dpkg_query()
            dut.expect_call(
                ["dpkg", "--compare-versions", "..."],
                returncode=1,
            )
            paths = dut.expect_apt_install()
            names = self._extract_debian_package_names_from_paths(paths)
            self.assertEqual(names, {"bazelisk"})
            if _is_ubuntu_distro("noble"):
                # The DUT should finish installing GCC 14.
                dut.expect_dpkg_query()
                self.assertEqual(
                    set(dut.expect_apt_install()),
                    {"libstdc++-14-dev", "libgfortran-14-dev"},
                )
            # The DUT should check locales and then generate what's missing.
            dut.expect_locale_query()
            dut.expect_locale_gen()

        # The DUT prefetches bazel.
        dut.expect_call(["bazel", "version"])

        dut.finish()
        self._check_developer_stdout_and_source_results(dut=dut)
        self.assertEqual(dut.returncode, 0)

    def test_developer_completed(self):
        """Checks --developer when everything is already installed (as if a
        prior run had already succeeded)."""
        dut = InstallPrereqsActor(test_case=self)
        dut.installed_packages = {
            "bazelisk": EXPECTED_BAZELISK,
            "kcov": EXPECTED_KCOV,
        }
        dut.locales = ["en_US.utf8"]
        dut.start(args=["--developer", "-y"])

        if sys.platform != "darwin":
            # The DUT should install many Ubuntu packages (after confirming
            # that they are missing).
            dut.expect_dpkg_query(default_version="999")
            # The DUT confirms that bazelisk (etc) is already installed, and
            # doesn't install anything further.
            dut.expect_dpkg_query()
            if _is_ubuntu_distro("noble"):
                # The DUT confirms that GCC 14 is already fully installed, and
                # doesn't install anything further.
                dut.expect_dpkg_query(default_version="14.x.x")
            # The DUT should check the locale we need is already there.
            dut.expect_locale_query()

        # The DUT prefetches bazel.
        dut.expect_call(["bazel", "version"])

        dut.finish()
        self.assertFalse(dut.did_apt_update)
        self._check_developer_stdout_and_source_results(dut=dut)
        self.assertEqual(dut.returncode, 0)


logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
