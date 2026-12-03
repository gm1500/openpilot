import importlib.util
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch


# Load this stdlib-only helper without importing the device hardware package.
spec = importlib.util.spec_from_file_location("cellular_network", Path(__file__).resolve().parents[3] / "common/hardware/comma/network.py")
assert spec is not None and spec.loader is not None
network = importlib.util.module_from_spec(spec)
spec.loader.exec_module(network)


class FakeFirewall:
  def __init__(self):
    self.rules = []
    self.calls = []
    self.check_error = 0
    self.mutation_error = 0
    self.timeout = False

  def run(self, args, **kwargs):
    self.calls.append((args, kwargs))
    action = next(a for a in args if a in ("-C", "-A", "-D"))
    rule = tuple(args[args.index(action) + 1:])
    if self.timeout:
      self.timeout = False
      raise subprocess.TimeoutExpired(args, kwargs["timeout"])
    if action == "-C":
      code = self.check_error or (0 if rule in self.rules else 1)
      self.check_error = 0
    elif self.mutation_error:
      code, self.mutation_error = self.mutation_error, 0
    else:
      if action == "-A":
        self.rules.append(rule)
      else:
        self.rules.remove(rule)
      code = 0
    result = subprocess.CompletedProcess(args, code, stdout="", stderr="test failure" if code > 1 else "")
    if kwargs.get("check") and code:
      raise subprocess.CalledProcessError(code, args, output=result.stdout, stderr=result.stderr)
    return result


class TestCellularTtl(unittest.TestCase):
  def setUp(self):
    self.firewall = FakeFirewall()
    self.run_patch = patch.object(network.subprocess, "run", side_effect=self.firewall.run)
    self.run_patch.start()
    self.addCleanup(self.run_patch.stop)
    self.driver_patch = patch.object(network, "WWAN_DRIVER")
    self.driver = self.driver_patch.start()
    self.addCleanup(self.driver_patch.stop)
    self.driver.resolve.return_value = Path("/sys/bus/usb/drivers/cdc_ether")
    self.owned_rule = tuple(network.CELLULAR_TTL_RULE)

  def configure(self, apn="sp.telus.com", modem="EG25GGBR07A08M2G"):
    network.configure_cellular_ttl(apn, modem)

  def test_supported_apns_are_normalized(self):
    for apn in ("sp.telus.com", "isp.telus.com", "  SP.TELUS.COM\n"):
      with self.subTest(apn=apn):
        self.firewall.rules.clear()
        self.configure(apn)
        self.assertEqual(self.firewall.rules, [self.owned_rule])

  def test_other_apns_and_modems_keep_default_ttl(self):
    for apn, modem in ((None, "EG25"), ("", "EG25"), ("internet", "EG25"),
                       ("sp.telus.com.evil", "EG25"), ("sp.telus.com", "EG916"), ("sp.telus.com", "")):
      with self.subTest(apn=apn, modem=modem):
        self.configure(apn, modem)
        self.assertEqual(self.firewall.rules, [])

  def test_ecm_required(self):
    self.driver.resolve.return_value = Path("/sys/bus/usb/drivers/qmi_wwan")
    self.configure()
    self.assertEqual(self.firewall.rules, [])

  def test_rule_only_rewrites_default_ttl_on_cellular_output(self):
    self.configure()
    rule = self.firewall.rules[0]
    self.assertEqual(rule[0], "OUTPUT")
    self.assertEqual(rule[rule.index("-o") + 1], "wwan0")
    self.assertEqual(rule[rule.index("--ttl-eq") + 1], "64")
    self.assertEqual(rule[rule.index("--ttl-set") + 1], "65")

  def test_late_modem_readiness_and_disconnect(self):
    self.driver.resolve.side_effect = FileNotFoundError()
    self.configure()
    self.assertEqual(self.firewall.rules, [])
    self.driver.resolve.side_effect = None
    self.configure()
    self.assertEqual(self.firewall.rules, [self.owned_rule])
    self.driver.resolve.side_effect = FileNotFoundError()
    self.configure()
    self.assertEqual(self.firewall.rules, [])

  def test_repeated_polls_do_not_duplicate_and_restore_cleared_rule(self):
    for _ in range(3):
      self.configure()
    self.assertEqual(self.firewall.rules, [self.owned_rule])
    self.firewall.rules.clear()
    self.configure()
    self.assertEqual(self.firewall.rules, [self.owned_rule])

  def test_apn_change_only_removes_owned_rule(self):
    manual = ("OUTPUT", "-o", "wwan0", "-j", "TTL", "--ttl-set", "65")
    wifi = ("OUTPUT", "-o", "wlan0", "-j", "TTL", "--ttl-set", "65")
    self.firewall.rules = [manual, wifi]
    self.configure()
    self.configure("internet")
    self.assertEqual(self.firewall.rules, [manual, wifi])

  def test_modem_or_data_mode_change_removes_rule(self):
    self.configure()
    self.configure(modem="EG916")
    self.assertEqual(self.firewall.rules, [])
    self.configure()
    self.driver.resolve.return_value = Path("/sys/bus/usb/drivers/qmi_wwan")
    self.configure()
    self.assertEqual(self.firewall.rules, [])

  def test_lock_failure_does_not_insert_and_next_poll_retries(self):
    self.firewall.check_error = 4
    with self.assertRaises(subprocess.CalledProcessError):
      self.configure()
    self.assertEqual(self.firewall.rules, [])
    self.configure()
    self.assertEqual(self.firewall.rules, [self.owned_rule])

  def test_timeout_is_bounded_and_retryable(self):
    self.firewall.timeout = True
    with self.assertRaises(subprocess.TimeoutExpired):
      self.configure()
    self.configure()
    self.assertEqual(self.firewall.rules, [self.owned_rule])
    for args, kwargs in self.firewall.calls:
      self.assertEqual(args[:5], ["sudo", "-n", "iptables", "-w", "2"])
      self.assertEqual(kwargs["timeout"], 3)

  def test_failed_add_and_delete_are_retried(self):
    self.firewall.mutation_error = 1
    with self.assertRaises(subprocess.CalledProcessError):
      self.configure()
    self.assertEqual(self.firewall.rules, [])
    self.configure()
    self.firewall.mutation_error = 1
    with self.assertRaises(subprocess.CalledProcessError):
      self.configure("internet")
    self.assertEqual(self.firewall.rules, [self.owned_rule])
    self.configure("internet")
    self.assertEqual(self.firewall.rules, [])


if __name__ == "__main__":
  unittest.main()
