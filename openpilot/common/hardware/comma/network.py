import subprocess
from pathlib import Path


WWAN_DRIVER = Path("/sys/class/net/wwan0/device/driver")
TELUS_APNS = {"sp.telus.com", "isp.telus.com"}
IPTABLES = ["sudo", "-n", "iptables", "-w", "2", "-t", "mangle"]
CELLULAR_TTL_RULE = ["OUTPUT", "-o", "wwan0", "-m", "comment", "--comment", "batmobile-telus-ttl65",
                     "-m", "ttl", "--ttl-eq", "64", "-j", "TTL", "--ttl-set", "65"]


def configure_cellular_ttl(apn: str | None, modem_version: str) -> None:
  # EG25 ECM adds a routed hop. This TELUS setup needs TTL 65 on the host;
  # only adjust the default TTL, preserving explicit hop limits used by diagnostics.
  enabled = (apn or "").strip().lower() in TELUS_APNS and modem_version.startswith("EG25")
  if enabled:
    try:
      enabled = WWAN_DRIVER.resolve(strict=True).name == "cdc_ether"
    except OSError:
      enabled = False

  result = subprocess.run([*IPTABLES, "-C", *CELLULAR_TTL_RULE], capture_output=True, text=True, timeout=3)
  if result.returncode not in (0, 1):
    raise subprocess.CalledProcessError(result.returncode, result.args, output=result.stdout, stderr=result.stderr)

  if enabled != (result.returncode == 0):
    action = "-A" if enabled else "-D"
    subprocess.run([*IPTABLES, action, *CELLULAR_TTL_RULE], check=True, capture_output=True, text=True, timeout=3)
