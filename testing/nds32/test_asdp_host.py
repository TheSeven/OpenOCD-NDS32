import os
from pathlib import Path
import subprocess
import tempfile
import unittest


TOOLS = Path(__file__).parent
SOURCE = Path(os.environ.get(
    "OPENOCD_NDS32_SOURCE", str(TOOLS.resolve().parents[1])
))
BUILD = Path(os.environ.get("OPENOCD_NDS32_BUILD", str(SOURCE)))


@unittest.skipUnless((BUILD / "config.h").exists(), "configure the OpenOCD build first")
class AsdpHostTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        cls.binary = Path(cls.temp.name) / "asdp-host-test"
        subprocess.run([
            "cc", "-std=gnu11", "-DHAVE_CONFIG_H", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-parameter", "-ffunction-sections", "-fdata-sections",
            "-I", str(BUILD), "-I", str(SOURCE / "src"),
            str(TOOLS / "test_asdp_host.c"), "-Wl,--gc-sections",
            "-o", str(cls.binary),
        ], check=True)

    def test_dynamic_discovery_and_absent_memory_fallback(self):
        subprocess.run([self.binary, "descriptors"], check=True, timeout=5)

    def test_sixteen_command_pipeline_and_clock_state(self):
        subprocess.run([self.binary, "pipeline"], check=True, timeout=5)

    def test_timeout_preserves_prefix_and_drains_canceled_commands(self):
        subprocess.run([self.binary, "timeout"], check=True, timeout=5)

    def test_invalid_tag_is_rejected_and_window_drained(self):
        subprocess.run([self.binary, "tag"], check=True, timeout=5)

    def test_transport_error_cancels_without_retry(self):
        subprocess.run([self.binary, "transport"], check=True, timeout=5)

    def test_target_endian_conversion_partial_prefix_and_chain_fallback(self):
        subprocess.run([self.binary, "endian"], check=True, timeout=5)

    def test_malformed_responses_preserve_prior_blocks_and_drain(self):
        subprocess.run([self.binary, "malformed"], check=True, timeout=5)

    def test_cleanup_failure_preserves_fully_completed_read_and_write_blocks(self):
        for mode in ("cleanup", "write-cleanup", "cleanup-endian", "write-cleanup-endian"):
            with self.subTest(mode=mode):
                subprocess.run([self.binary, mode], check=True, timeout=5)

    def test_zero_initial_clock_cannot_mark_disconnected_probe_connected(self):
        subprocess.run([self.binary, "zero"], check=True, timeout=5)

    def test_write_pipeline_preserves_payloads_and_partial_final_window(self):
        subprocess.run([self.binary, "write-pipeline"], check=True, timeout=5)

    def test_write_timeout_preserves_prefix_without_retry_or_rollback(self):
        subprocess.run([self.binary, "write-timeout"], check=True, timeout=5)

    def test_write_failures_drain_or_cancel_without_retry(self):
        for mode in ("write-tag", "write-transport", "write-unsupported", "write-malformed"):
            with self.subTest(mode=mode):
                subprocess.run([self.binary, mode], check=True, timeout=5)

    def test_write_endian_conversion_keeps_source_and_chain_fallback(self):
        subprocess.run([self.binary, "write-endian"], check=True, timeout=5)
