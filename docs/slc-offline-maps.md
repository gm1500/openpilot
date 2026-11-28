# SLC preferences and offline maps

This feature is integrated into `batmobile`. Sentry route uploads wait while driving, and map requests have priority over upload traffic. Normal driving uploads otherwise retain their existing behavior.

## Settings → SLC

The comma 3X settings panel provides:

| Setting | Options |
| --- | --- |
| Speed Limit Control | Same enable state as the onroad SLC button |
| Advanced speed limit changes | Off by default; anticipate lower limits/advisories and a confirmed highway merge |
| New speed limit | Automatic; Lower only; SET to accept |
| After manual override | Resume at the next changed limit; SET only |
| Offset type | km/h or mph, following the device unit setting; Percent |
| Speed offset | −/+ buttons, steps of 5, range −30 to +30; default zero |
| Map area | North America (Canada, U.S., Mexico); individual country |
| Offline maps | Download, Update, Delete, Cancel; progress, storage and download date |
| Automatic map updates | Manual (default); Daily; Weekly |
| Weekly update day | Monday through Sunday; shown when Weekly is selected |

When you engage with SET without a mapped limit, SLC uses **Initial Max Speed** from Settings → Toggles, or your current speed if it is higher.

Offsets affect the cruise target, not the displayed posted limit. Targets keep the existing 8–145 km/h bounds and only operate on cars supporting the existing SLC integration. Ordinary cruise +/− buttons retain manual control. Fresh valid current-road limits apply on the first update, with no extra two-second warning or qualification delay. Publisher, GPS, heading and road-match validity checks remain required. SET explicitly accepts a fresh map limit; the existing current-speed floor on explicit SET is unchanged.

“Lower only” compares the new adjusted target with the current cruise setting. “SET to accept” waits for explicit map SET (including re-engagement with SET). Manual override preferences govern when automatic following resumes after the driver adjusts cruise. Defaults preserve the prior automatic behavior with no offset.

### Advanced speed limit changes

This optional setting anticipates an upcoming mapped limit before entering its segment,
using the existing measured-motion history and a fresh model path when choosing between
connected forks. A lower target can start within the estimated distance needed to
reduce speed at 1 m/s² plus two seconds of travel (minimum 50 m, maximum 300 m).
This is a target-selection trigger; the longitudinal planner still controls braking.
An untagged ramp chain can be searched up to 1 km ahead to find the next speed,
without applying it outside these approach bounds. An advisory can supply that
target when the receiving segment has no legal-speed tag; unresolved legal tags
are never bypassed with an advisory.

Ordinary higher limits still wait for entry. The exception is an on-ramp with no
mapped legal/advisory restriction and exactly one directed continuation onto a
one-way motorway or trunk road. A fresh, low-uncertainty model path must agree with
the connected geometry, heading must be within 15 degrees of the receiving road,
and predicted curvature at the target speed must imply no more than 1.5 m/s²
lateral acceleration. Once this geometry is valid, its speed can be selected within
eight seconds of travel, capped at 250 m. Missing map tags do not prove a road has
no restriction; this remains an experimental map-based target.
There is no additional consumer timer for a valid preview or current-road limit.
The two-second term in the lower-limit approach distance is a travel allowance,
not a warning delay. Ordinary higher limits apply immediately upon a valid road-entry
match. A fresh upcoming different limit can be displayed before the approach bounds
permit changing SET. The green pulse follows an actual selected speed adjustment;
it does not impose a delay and is independent of the unadjusted posted-limit value.
Missing or stale preview data clears that display candidate and cannot authorize SET.


The model path compares road shape; it does not identify legal speeds, measure traffic
flow, or guarantee which exit the driver will take. Competing branches must have actual
shared-node connectivity, sufficiently different geometry and a consistent winner
under heading perturbations. Without usable model geometry, a unique directed route
can still supply a preview. Offline maps support existing same-road continuations and
an untagged one-way ramp's sole one-way receiving road at an identical endpoint
with a merge angle of at most 45 degrees;
they do not infer fork topology. An existing ramp advisory and unresolved restrictions
block continuation beyond them. These preview connections never alter the current-road matcher or
traffic-control graph.

Offsets and manual override policies still apply. A preview does not release no-speed
E2E fallback before actual road entry. Early target selection is not a promise that
the vehicle will physically reach the new speed by the sign or merge.
Normal longitudinal planning determines the acceleration/deceleration. Recorded-data
replay and regression tests do not replace on-device road validation.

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

Run while parked with stable power. The helper updates `batmobile`, updates submodules and LFS assets, verifies or repairs the pinned geographic-timezone dependencies, rebuilds the native parameter registry without build-cache reuse, verifies the new keys, checks the branch's AGNOS requirement, and reboots only after success. It never changes Sentry enable or shutdown preferences and never deletes footage or installed maps. It refuses tracked local changes or a pending shutdown.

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
git fetch origin batmobile &&
git show FETCH_HEAD:tools/slc_update.sh > /tmp/slc-update.sh &&
tmux new-session -s slc-update bash -ic 'bash /tmp/slc-update.sh batmobile; exec bash'
```

If SSH disconnects during the build, reconnect with `tmux attach -t slc-update`. The log is `/data/slc-update.log`. A successful reboot ends the SSH/tmux session. The native rebuild is required for these new settings; rebooting an unrecompiled old registry is insufficient.

Validation includes packed map decoding, interrupted/corrupt installs, restart persistence, shared-region deletion, storage reserves, map fallback, speed-tag reconciliation, and cruise override policies. Real installed-tile/GPS replay verifies the reported same-way disagreement; future provider data and changed road conditions still require road validation.
