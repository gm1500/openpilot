# Speed Limit Control and offline maps

## How SET and the map work together

Automatic SLC follows the mapped limit plus your offset, up to your requested cruise speed. With an initial maximum of 120 km/h and no offset, entering a 100 zone lowers SET to 100. A later 110 zone restores 110. A 130 zone restores at most 120.

- **SET at engagement** uses your current speed if it is higher than the current-road target or the initial maximum. For example, at 125 km/h with a 100 map limit and a 120 initial maximum, SET captures 125. If a lower preview is already showing, SET captures your speed above both that preview and the initial maximum. Otherwise the lower preview applies. The hard maximum remains 145 km/h.
- **Manual adjustment** starts from the displayed number. A tap changes one display unit. Holding steps to five-unit marks. Selecting 110 in a 100 zone shows **MAP HOLD** and keeps 110 while that target remains. Selecting 95 in that zone makes 95 the new ceiling. While accelerating with the pedal, pressing SET/− can capture the higher vehicle speed. Speed drift alone never updates SET.
- **Missing map data** holds the displayed SET. If the same target returns after a dropout, a manual adjustment made during the gap still applies. A different target, including a new lower preview, restores automatic limits. When no target has yet been seen, the first valid match applies.
- **RES** recalls the previous applied SET, subject to the current map target. Disengaging or switching SLC off clears the temporary override. Switching SLC off leaves the visible SET in place and drops any higher stored request.
- **On screen** the sign shows the limit before the offset and the number below it shows SET. A matched advisory can supply a target when no legal speed is available. Tap the sign to toggle SLC. The green pulse ends when speed settles or the driver intervenes.

The native planner still handles braking, following traffic and curve speed. Actual road speed can overshoot during a change or on a hill.

## Settings on the comma 3X

| Setting | Behavior |
| --- | --- |
| Speed Limit Control | Enabled by default, shared with the onroad sign |
| Advanced speed limit changes | Off by default. Allows an earlier reduction for a confirmed lower limit or advisory |
| Offset type | Fixed km/h or mph in display units, or percent |
| Speed offset | Steps of 5 from −30 to +30, initially zero |
| Map area | North America or an individual country |
| Offline maps | Download, update, delete and cancel, with storage and progress feedback |
| Automatic map updates | Manual, daily or weekly, with a weekday selector |

### Advanced speed limit changes

The map service checks direction and connected road geometry. At a fork it can use a fresh model path to identify the more likely branch. This read-only comparison supplies no steering commands. It searches up to 300 m on ordinary roads and up to 1 km on untagged or advisory-only ramps. A qualifying lower preview can reduce the target as soon as it is available. A higher preview never raises the current setting. Even with Advanced disabled, a predicted limit ahead on a ramp cannot release a lower cap. Map predictions can be wrong, particularly around exits and construction.

## Persistent downloads

Maps live under `/data/maps/slc`, outside the openpilot checkout. They survive reboots and branch updates. They are not erased by the normal recording deleter. Both United States and North America include Alaska and Hawaii; individual U.S. states are not offered in the area picker. The country catalog determines other geographic coverage. Regions overlap, and shared groups are downloaded once and retained while another installed region uses them.

Manual bulk downloads and updates run while parked on any connected network reported as unmetered. The existing **Cellular Metered** setting controls cellular eligibility; turn it off to allow cellular downloads. Wi-Fi uses its own metered setting. Eligibility follows `deviceState.networkMetered`, so a toggle change takes effect when hardwared refreshes the network state (normally within about ten seconds). A metered connection, disconnection or driving pauses the job. Completed map groups survive cancellation, connection loss and reboot. An interrupted group restarts, while completed groups are reused by **Download**. **Update** refreshes every group in the selected area. Old groups stay usable until their replacements validate and install atomically. **Delete** removes the selected region and groups no other installed region owns.

Downloads preserve at least 5 GB **and** 10% of total storage for recordings. A large continent can require several GB; there is no reliable fixed size estimate in the provider catalog. Download status reports installed size. Archive paths, sizes, schema, tile bounds and gzip checksums are checked before installation. A manual download error stops the job; Download can resume the retained groups. Scheduled jobs keep progress and retry after one hour.

Each archive request uses a unique refresh query and cache-revalidation headers. The fixed package URL can otherwise return an older CDN response even while the provider advertises a newer build. A valid Last-Modified header is required; its date, ETag, archive SHA-256 and refresh-policy version are recorded only after validation and atomic installation. A response older than the installed source date is rejected. This verifies the downloaded package identity and prevents a known rollback; it does not certify the age or correctness of the OSM edits inside the package.

## Automatic refreshes

Choose **Daily** or **Weekly** and a weekday in Settings → SLC. Manual is the initial setting. Automatic updates refresh every fully downloaded region on **unmetered Wi-Fi while offroad**, even if Cellular Metered is off. They pause when driving starts, Wi-Fi disconnects, or the connection becomes metered. Partially downloaded regions still require an explicit Download.

Daily uses the local calendar day. Weekly uses the most recent selected weekday, catching up at the next parked Wi-Fi connection if the device was off or away. The saved geographic timezone handles daylight-saving changes; UTC is used until a local timezone is known. An invalid system clock cannot schedule downloads. A completed manual update satisfies that period too, and overlapping regions reuse groups already refreshed during the period.

Installed maps and their last successful update date remain available during replacement. Progress and the one-hour failure retry survive restart. Cancel suppresses automatic refreshes for all installed areas for the current calendar period; manual Update remains available. Selecting Manual cancels an automatic job without deleting maps. Cancel a running job before requesting another download or deletion; a rejected request never discards its progress.

After upgrading from the older download policy, unchecked groups are refreshed at the next eligible scheduled opportunity even if the region was downloaded earlier that day. Resumed refresh jobs revisit unchecked completed groups and retain checked progress. Cancellation still suppresses the current period.

## Map behavior

Installed tiles provide an independent local speed-limit fallback when the normal live road cache is unavailable. Disk reads run separately from network requests, so an online timeout cannot block the offline lookup. GPS freshness, road matching, direction, conditional-speed handling and candidate validity checks still apply. An untagged or ambiguous road can still have no usable limit.

Live maps work without installing any regional packages. The live query remains 1.5 km on the original Overpass provider, with the same 2 MiB response limit and fresh-position/coverage checks. A fresh online result takes priority. The bulk format does not contain OSM node IDs or complete junction topology, so offline geometry is not used to invent junction connections. Live data continues to supply richer junction/control information. This version therefore supports offline speed limits, not complete offline replacement of every map-derived feature.

For offline speed matching, the reader preserves the road class and route reference.
An established match can follow a unique end-to-start continuation with the same
class, route reference (or name when no reference exists) and permitted direction,
provided its endpoint tangents differ
by no more than 15 degrees. This inference is limited to four pieces and the existing
measured-travel bound; the new match must be within 15 m and 12 degrees of the vehicle.
Ramps, interior crossings, nearby parallel roads and ambiguous main-road forks do
not qualify. The new piece's own speed/advisory/conditional tags apply immediately;
there is no timed hold of a previous speed. The inferred continuations are separate
from node connectivity and cannot produce junctions or traffic-control targets.
A cosmetic name change on the same route reference does not break continuity.
At a unique sequential boundary, a second candidate projected to its unentered
start does not blank the established current limit. This exemption requires an
established match and exactly two candidates; it does not choose the higher
upcoming speed before road entry or bypass a third branch.
Existing downloaded tiles work without a new download or format migration.
GPS replay against published regional tiles reproduced 20 boundary dropouts before
this change and none afterward, after initial road acquisition. Regression tests
cover real speed changes, unknown restrictions, ramps, crossings, ambiguous forks,
reverse way geometry and unchanged live-node requirements. Replay and unit tests
do not replace on-device road validation.

When the car leaves the live query circle, the offline matcher uses recent live speed tags for a unique identical way ID, complete geometry and allowed direction. Endpoint-only trims or extensions are also accepted when all interior coordinates agree and the changed endpoints are collinear within 10 cm. This exception is checked on every position: the car must project at least 3 m inside each edited boundary of the shared span; unchanged endpoints retain normal matching. It uses the fresh geometry without live node IDs, so previews cannot follow a discarded old tail. Different IDs, duplicate IDs, changed interiors, reversed shapes and changed allowed directions remain excluded; general tracker-history matching still requires identical geometry.

Reconciled tags expire with the existing ten-minute live cache or are replaced by the next live response. Raw legal/advisory, directional and conditional tags are reconciled before matching, so schedules are reevaluated and removed or unsupported limits do not revive old offline values. Offline coverage remains required; no junction topology is inferred and nothing is written to the installed tiles.

Source, matched way ID and published limits are logged on changes as `mapd.speed_source`, including transitions to no match. `offline+live` identifies offline geometry using reconciled live speed tags. A newly fetched map is not proof that its speed tags reflect current signs.

Live retrieval allows 30 seconds of server execution and a 45-second socket read timeout, with a 60-second response budget checked after each chunk (a final blocked read is bounded separately by the socket timeout). Normal failed-request waits are 30, then 60 seconds, capped at 60; a server's longer `Retry-After` is respected. A new Wi-Fi/cellular connection can shorten a failed-request wait to five seconds after the last attempt, without bypassing server cooldowns or triggering needless successful-cache refreshes. Requests remain serial and run outside the map publication/control loop.

A successful slow download counts toward the normal 30-second refresh interval, so a car that has already travelled 700 m does not wait another 30 seconds before querying its current position. Municipal queries also use an updated fix after road downloads. Request start, HTTP/error status, duration, header wait, response bytes and road count are logged without coordinates or response bodies. No live cache is written to disk. Server availability and slow responses can still leave gaps; installed regional maps remain optional fallback coverage.

Regional packages use the public `map-data.pfeifer.dev` service used by the upstream map downloader. Availability and source age depend on that provider. “Last update” means the local download date. Map data © OpenStreetMap contributors, under the Open Database License; see `openpilot/third_party/offline_maps/README.md` for provenance.

## Install / update

Run while parked with stable power. The helper updates `sierra-plus-154`, updates submodules and LFS assets, verifies or repairs the pinned geographic-timezone dependencies, rebuilds the native parameter registry without build-cache reuse, verifies the new keys, checks the branch's AGNOS requirement, and reboots only after success. It never changes Sentry enable or shutdown preferences and never deletes footage or installed maps. It refuses tracked local changes or a pending shutdown.

AGNOS does not install new Python packages during an ordinary branch refresh.
The parked helper checks `timezonefinder==8.2.0` and `tzdata==2026.6`, a real
Edmonton coordinate lookup, and civil-time conversion in a fresh interpreter.
If repair is needed, it pins missing dependencies from `uv.lock` and constrains
other installed packages to their existing versions. A failed install or lookup
stops before build/reboot. Run the helper after updating the branch to repair
the missing package seen in A7 logs; pushing this code does not install it on a
vehicle. No package installation runs from the driving processes or launcher.
The helper requires a clean checkout that can fast-forward or is already current;
use the normal branch updater to receive a consolidated history first.

```sh
cd /data/openpilot &&
git fetch origin sierra-plus-154 &&
git show FETCH_HEAD:tools/slc_update.sh > /tmp/slc-update.sh &&
tmux new-session -s slc-update bash -ic 'bash /tmp/slc-update.sh sierra-plus-154; exec bash'
```

If SSH disconnects during the build, reconnect with `tmux attach -t slc-update`. The log is `/data/slc-update.log`. A successful reboot ends the SSH/tmux session. The native rebuild is required for these new settings; rebooting an unrecompiled old registry is insufficient.

Validation includes packed map decoding, interrupted/corrupt installs, restart persistence, shared-region deletion, storage reserves, map fallback, speed-tag reconciliation, and driver-set ceilings. Real installed-tile/GPS replay verifies the reported same-way disagreement; future provider data and changed road conditions still require road validation.
