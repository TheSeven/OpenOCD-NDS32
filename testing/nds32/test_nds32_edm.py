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


@unittest.skipUnless((BUILD / "config.h").exists(),
                     "build the patched upstream OpenOCD first")
class Nds32EdmTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        cls.binary = Path(cls.temp.name) / "nds32-edm-test"
        subprocess.run([
            "cc", "-std=gnu11", "-DHAVE_CONFIG_H", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-parameter", "-ffunction-sections", "-fdata-sections",
            "-I", str(BUILD), "-I", str(SOURCE / "src"),
            str(TOOLS / "test_nds32_edm.c"), str(SOURCE / "src/target/nds32_reg.c"),
            "-Wl,--gc-sections", "-o", str(cls.binary),
        ], check=True)
        cls.mmu_binary = Path(cls.temp.name) / "nds32-mmu-test"
        subprocess.run([
            "cc", "-std=gnu11", "-DHAVE_CONFIG_H", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-parameter", "-ffunction-sections", "-fdata-sections",
            "-I", str(BUILD), "-I", str(SOURCE / "src"),
            str(TOOLS / "test_nds32_mmu.c"),
            "-Wl,--gc-sections", "-o", str(cls.mmu_binary),
        ], check=True)

    def test_attaching_to_halted_core_does_not_nest_debug_interrupts(self):
        subprocess.run([self.binary, "attach"], check=True, timeout=5)

    def test_memory_validation_and_per_core_endianness(self):
        subprocess.run([self.binary, "memory"], check=True, timeout=5)

    def test_bulk_acceleration_does_not_retry_errors_or_gate_addresses(self):
        subprocess.run([self.binary, "bulk"], check=True, timeout=5)

    def test_bulk_writes_preserve_access_modes_and_do_not_retry_failures(self):
        subprocess.run([self.binary, "bulk-writes"], check=True, timeout=5)

    def test_io_errors_propagate_and_exception_guard_recovers(self):
        subprocess.run([self.binary, "failures"], check=True, timeout=5)

    def test_mpu_protection_does_not_attempt_mmu_translation(self):
        subprocess.run([self.mmu_binary], check=True, timeout=5)

    def test_resume_clears_pending_dbgi_only_on_supported_edm(self):
        subprocess.run([self.binary, "resume"], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
