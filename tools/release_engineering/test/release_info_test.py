import unittest

from tools.release_engineering import release_info as mut


class TestReleaseInfo(unittest.TestCase):
    def test_parse_version(self):
        self.assertEqual(mut.parse_version("1.2.3"), ("v1.2.3", "1.2.3"))
        self.assertEqual(mut.parse_version("v1.2.3"), ("v1.2.3", "1.2.3"))
        for bad in ("1.2", "vv1.2.3", "1.2.3rc1", ""):
            with self.assertRaises(mut.VersionError):
                mut.parse_version(bad)

    def test_upload_count(self):
        # The release playbook tells the releaser to attach 30 files.
        names = mut.release_upload_filenames("v1.60.0")
        self.assertEqual(len(names), 30)
        self.assertEqual(len(set(names)), 30)
        self.assertIn("drake-1.60.0-src.tar.gz.sha256", names)
        self.assertIn("drake-dev_1.60.0-1_amd64v3-resolute.deb", names)
        # With or without the "v", the answer is the same.
        self.assertEqual(names, mut.release_upload_filenames("1.60.0"))

    def test_staging_jobs(self):
        self.assertEqual(len(mut.STAGING_JOBS), 9)
        self.assertEqual(len(set(mut.STAGING_JOBS)), 9)

    def test_other_jobs(self):
        for job in (mut.DOCUMENTATION_JOB, mut.MIRROR_TO_S3_JOB):
            self.assertNotIn(job, mut.STAGING_JOBS)
