# POC: E2E uncertainty-adaptive lane assistance (Sierra)

Based on batmobile 056bd132547d92e9dff6a28a29374f0240c3808d. Not merged to batmobile.

## Intention

- Two-line probability acquisition/retention is relaxed to 0.60 with model lane std <=0.30 m. The 0.75-s acquisition, width geometry, three-way consensus, line-change guards and conservative learned-width single-line rules remain in place.
- **Updated baseline preservation:** lane pairs with probability >=0.92 on both sides receive exactly 1.0x the *unmodified* anchor target when E2E uncertainty boost is zero, regardless of otherwise-qualified 0.00–0.30 m line standard deviation. The original steady-state bias loop remains unchanged. Newly admitted 0.60–<0.92 probability paint gets a 0.25x–<1.0x reduced contribution, with no uncertainty boost; this category was not eligible for original strong-pair admission.
- Above 0.92 probability, a *positive-only* additional boost ramps smoothly to full eligibility by 0.98, multiplied by measured paint precision and E2E normalized uncertainty; its maximum is +0.75x before existing curvature and rate limits. It cannot diminish previous high-confidence centering, and low-confidence paint cannot get extra steering merely because E2E uncertainty is high.
- E2E path std is interpreted as an uncertainty estimate, not a calibrated probability that the trajectory is correct. Read raw plan_stds only, not disengagement-derived red/yellow/green.
- Calibration: in previous F4/F5 active highway data, median yStd at 45 m was ~0.076–0.077 m, 90th percentile ~0.10–0.107 m. Stronger assistance ramps at normalized yStd/distance 0.0022–0.0045 (0.099–0.203 m at 45 m), capped at 75% additional curvature before the existing rate and curvature limits.
- At speed below 16 m/s, use a short bounded lookahead using existing lane and monotonically increasing E2E position samples; the model prediction is NEVER extrapolated past the stop. At least 8 m shared horizon and three samples are required. Low-speed curvature cap ramps to 0.002 1/m, further limited by 0.25 m/s²; GM steering limits remain downstream. If the path is too short, retain stock E2E rather than invent an anchor.
- Updated after route 0000013f: both painted inner lane lines interpolate yellow (low qualified lane authority) to green (high qualified authority), rather than using the magnitude of actual steering correction. Existing assistFraction still reports actual limited curvature, while new assistWeight at schema ordinal 7 is the UI-only colour signal. Green may mean no steering correction is needed. The last 12% of the colour scale is reserved for extra E2E-uncertainty authority. Learned-width virtual lines are not drawn.

## Verification plan

Run modeld lane policy tests, style tests, synthetic short lead stopped path cases, and actual GM rlog replay before any road-use decision. F4/F5 include mostly highway speed and do NOT validate the low-speed threshold; request current slow urban/lead segments before authorizing road steering trials. Telemetry fields in modelV2.lanePolicy: assistFraction and pathUncertainty.

Highway limit always remains 0.00045 1/m; only speeds <16 m/s use the additional low-speed authority. The 0.60/0.30 qualification does not relax narrow-width retention or single-line tracking. The POC does not add steering below 2.8 m/s.

The near-field lane-width fit is also limited to 3–max(20 m, 2×speed) below 16 m/s, rather than looking 55 m ahead when the plan ends near a stopped lead. Both painted lines require finite 0–0.30 m std regardless of probability; bad std falls back to E2E.


## Route 0000013f colour diagnostic (December 9, 2026)
- Examined 1,979 model frames over route elapsed 410-509 s from uploaded segments 6-8; recorded build fc55ba1.
- LanePolicy active 100%; both source flags painted 100%; minimum inner-line probability median 0.9904; left/right line std medians 0.0428/0.0504 m.
- 97.2% of frames have both p >= 0.92 and std <= 0.10 m.
- Median actual assistFraction 0.0484; no frames >= 0.50. Old magnitude-based colour was thus usually yellow.
- Median E2E path lateral std 0.097 m at 45m, and median normalized boost zero; E2E generally already centered.
- Proposed UI-only weight: 0.88 median before smoothing, 0.881 after applying a 0.4-s trust filter, with 99.0% of frames >=0.8. No change to steering input or curvature limits.
