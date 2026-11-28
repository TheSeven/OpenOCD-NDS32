import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


TOOLS = Path(__file__).parent
OPENOCD = os.environ.get("OPENOCD_ASDP")


@unittest.skipUnless(OPENOCD, "set OPENOCD_ASDP to the patched OpenOCD binary")
class UsbControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        cls.library = Path(cls.temp.name) / "mock-usb.so"
        flags = subprocess.check_output(
            ["pkg-config", "--cflags", "libusb-1.0"], text=True
        )
        subprocess.run(
            ["cc", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror",
             *shlex.split(flags), str(TOOLS / "mock_cmsis_dap_usb.c"),
             "-o", str(cls.library)],
            check=True,
        )

    def run_openocd(self, commands="", backend="usb_control", mode="control",
                    extra_config="", asdp=False):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "usb.log"
            environment = dict(os.environ, LD_PRELOAD=str(self.library),
                               MOCK_DAP_USB_LOG=str(log), MOCK_DAP_USB_MODE=mode)
            script = (
                "gdb port disabled; tcl port disabled; telnet port disabled; "
                f"adapter driver cmsis-dap; cmsis-dap backend {backend}; "
                "transport select jtag; adapter speed 1000; reset_config none; "
                f"cmsis-dap andes_sdp {'enable' if asdp else 'disable'}; "
                "jtag newtap mock cpu -irlen 4 -ircapture 0 -irmask 0; "
                f"{extra_config}; proc jtag_init {{}} {{}}; init; "
                f"{commands}; shutdown"
            )
            result = subprocess.run(
                [str(Path(OPENOCD).resolve()), "-c", script],
                env=environment, capture_output=True, text=True, timeout=15,
            )
            packets = log.read_text().splitlines() if log.exists() else []
            return result, packets

    def assert_ok(self, result):
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_control_autodetection_and_exact_report_setup(self):
        result, packets = self.run_openocd(backend="auto")
        self.assert_ok(result)
        self.assertIn("USB control interface", result.stderr)
        self.assertIn("C 210900020300020000f0", packets)
        self.assertIn("C a101000103004000", packets)
        self.assertTrue(all(packet.startswith("C ") for packet in packets))

    def test_control_full_64_byte_command_has_no_report_id_or_padding(self):
        data = bytes([0x7f] + list(range(63)))
        command = "cmsis-dap cmd " + " ".join(str(byte) for byte in data)
        result, packets = self.run_openocd(command, extra_config="cmsis-dap usb interface 3")
        self.assert_ok(result)
        self.assertIn("C 2109000203004000" + data.hex(), packets)
        self.assertIn("Returned data 00 01 02 03", result.stderr)

    def test_control_does_not_claim_unrelated_interfaces(self):
        for mode, config in [
            ("wrong-protocol", ""),
            ("unnamed", ""),
            ("control", "cmsis-dap usb interface 2"),
            ("control", "adapter serial another-probe"),
            ("claim-failure", ""),
        ]:
            with self.subTest(mode=mode, config=config):
                result, packets = self.run_openocd(mode=mode, extra_config=config)
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse(packets)

    def test_bulk_does_not_fall_back_to_control(self):
        result, packets = self.run_openocd(backend="usb_bulk")
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(packets)

    def test_bulk_remains_preferred_and_uses_bulk_transfers(self):
        result, packets = self.run_openocd(backend="auto", mode="bulk")
        self.assert_ok(result)
        self.assertIn("v2 bulk interface", result.stderr)
        self.assertTrue(packets)
        self.assertTrue(all(packet.startswith("B ") for packet in packets))
        self.assertIn("B 00f0", packets)

    def test_control_timeout_is_an_error(self):
        result, _ = self.run_openocd("cmsis-dap cmd 0x7e")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("CMSIS-DAP command failed", result.stderr)

    def test_control_short_write_is_an_error(self):
        result, _ = self.run_openocd("cmsis-dap cmd 0x7f 1 2 3", mode="short-write")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("short USB control command write", result.stderr)

    def test_control_carries_standard_jtag_scans(self):
        result, packets = self.run_openocd(
            'pathmove RESET IDLE; irscan mock.cpu 9; '
            'if {[drscan mock.cpu 32 0] ne "1000063d"} {error "bad IDCODE"}'
        )
        self.assert_ok(result)
        ids = [bytes.fromhex(packet[2:])[8] for packet in packets
               if packet.startswith("C 2109")]
        self.assertIn(0x02, ids)
        self.assertIn(0x14, ids)
        self.assertNotIn(0x90, ids)

    def test_control_carries_asdp_and_packet_split_scans(self):
        data = (1 << 519) | 1
        expected = f"{(data << 1):0132x}"
        result, packets = self.run_openocd(
            'pathmove RESET IDLE; irscan mock.cpu 9; '
            'if {[drscan mock.cpu 32 0] ne "1000063d"} {error "bad IDCODE"}; '
            'irscan mock.cpu 15; '
            f'if {{[drscan mock.cpu 521 0x{data:x}] ne "{expected}"}} {{error "bad BYPASS"}}',
            asdp=True,
        )
        self.assert_ok(result)
        writes = [bytes.fromhex(packet[2:]) for packet in packets
                  if packet.startswith("C 2109")]
        self.assertIn(bytes.fromhex("21090002030007009f415344500000"), writes)
        self.assertIn(bytes.fromhex("21090002030005008300000000"), writes)
        ids = [packet[8] for packet in writes]
        self.assertEqual(ids.count(0x9f), 3)
        clocks = [packet[8:] for packet in writes if packet[8] == 0x83]
        self.assertGreaterEqual(len(clocks), 2)
        self.assertEqual(clocks.count(bytes.fromhex("8300000000")), 1)
        self.assertEqual(clocks[-1], bytes.fromhex("8300000000"))
        self.assertGreater(ids.count(0x84), 1)
        self.assertIn(0x85, ids)
        self.assertNotIn(0x02, ids)
        self.assertNotIn(0x11, ids)
        self.assertNotIn(0x14, ids)


if __name__ == "__main__":
    unittest.main()
