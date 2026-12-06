import subprocess
from pathlib import Path


WWAN_DRIVER = Path("/sys/class/net/wwan0/device/driver")
IPV4_ROUTES = Path("/proc/net/route")
TELUS_APNS = {"sp.telus.com", "isp.telus.com"}
IPTABLES = ["sudo", "-n", "iptables", "-w", "2", "-t", "mangle"]
CELLULAR_TTL_RULE = ["OUTPUT", "-o", "wwan0", "-m", "comment", "--comment", "batmobile-telus-ttl65",
                     "-m", "ttl", "--ttl-eq", "64", "-j", "TTL", "--ttl-set", "65"]


def _ppp_is_cellular_default() -> bool:
  # Ignore Wi-Fi: PPP may be ready as its fallback. An unused PPP interface
  # must not disable the ECM fix, nor should a less-preferred PPP route.
  metrics = {"ppp0": float("inf"), "wwan0": float("inf")}
  for line in IPV4_ROUTES.read_text().splitlines()[1:]:
    fields = line.split()
    if len(fields) >= 8 and fields[0] in metrics and fields[1] == fields[7] == "00000000":
      flags = int(fields[3], 16)
      if flags & 0x1 and not flags & 0x200:  # RTF_UP, not RTF_REJECT
        metrics[fields[0]] = min(metrics[fields[0]], int(fields[6]))
  return metrics["ppp0"] < metrics["wwan0"]


def configure_cellular_ttl(apn: str | None, modem_version: str) -> None:
  # EG25 ECM adds a routed hop. This TELUS setup needs TTL 65 on the host;
  # only adjust the default TTL, preserving explicit hop limits used by diagnostics.
  enabled = (apn or "").strip().lower() in TELUS_APNS and modem_version.startswith("EG25")
  if enabled:
    try:
      enabled = WWAN_DRIVER.resolve(strict=True).name == "cdc_ether"
    except OSError:
      enabled = False
  if enabled:
    # AGNOS 20.8 uses PPP, but can still expose an unused ECM interface. Never
    # change PPP's TTL. If route probing fails, leave the firewall unchanged
    # and let hardwared retry on its next poll.
    enabled = not _ppp_is_cellular_default()

  result = subprocess.run([*IPTABLES, "-C", *CELLULAR_TTL_RULE], capture_output=True, text=True, timeout=3)
  if result.returncode not in (0, 1):
    raise subprocess.CalledProcessError(result.returncode, result.args, output=result.stdout, stderr=result.stderr)

  if enabled != (result.returncode == 0):
    action = "-A" if enabled else "-D"
    subprocess.run([*IPTABLES, action, *CELLULAR_TTL_RULE], check=True, capture_output=True, text=True, timeout=3)
