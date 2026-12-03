# Task 4 ledger — plan: 2026-12-02-ros-free-replanning-trajectory-output.md

Board base: 4f17a0d plus completed uncommitted Task3/inflated-query work.
Backup: /home/lckfb/orb-slam3/logs/ego/task4-safety.BSTaPv.

User authorized formal board checkout in place. /tmp/ego-task4-source is an edit/transport copy; board build is deliverable. Preserve sensor timing and relocation manifest; no commit/push requested.

Pre-flight: Task3 candidate still receives full p/v/a/dynamics/geometry certification; active old curve gets suffix geometry only. Unknown traversable unless raw occupied/inflated.
Pre-flight: Task2 stream remains virtual reference, StopRequested terminates output; no flight/controller command.
Ruling: emergency switch is bounded by current-map continuous verified frontier minus 50ms margin; delivery reserves 30ms and solver gets at most existing 200ms and at least 20ms. These are runtime options, initial engineering values requiring later real flight timing validation. Normal 500ms handoff remains unchanged.
Ruling: changed map suppresses sampling until exact-version suffix certificate arrives, with existing bounded certification timeout; a previous-map certificate is never reused as proof. Conservative suppression can create a logged output gap while map validation runs.
Ruling: urgent replan cancels queued/running normal job and pending candidate, replaces token/generation and bypasses normal retry delay; single solver worker remains cooperative. Non-cooperative solve cannot be preempted physically: frontier deadline still stops output safely.

- [x] suffix collision API and exact clipping
- [x] safety certificates, urgent schedule/deadlines and logs
- [x] board scenario contracts and existing regressions
- [x] ORB replay/window and fresh review

Suffix RED: API missing compile error on board. Safety RED: old runtime stopped ActiveTrajectoryInvalid without replan; front next!=old failed.
Ruling: suffix handles valid cubic splines using actual knots, including a single span and shifted knot origin; full candidate planner retains constructor-known uniform >=8 control-point restriction. This keeps geometry API independent from optimizer assumptions.
Ruling: urgent switch lead additionally capped at solver budget + delivery reserve (initially 230ms), rather than using the latest safe instant. Leaves more motion time for avoidance; a shorter safety window shortens solver budget further.
Test fixture correction: obstacle publication takes measurable map-copy time. Too-close obstacle moved from +25ms to +100ms so it remains ahead when published. Detour fixture uses y=.039 in a .04m voxel, allowing a smooth lateral departure before contact; candidate still undergoes real whole-curve validation. No production limits relaxed.

Final fresh review: one Important timing issue, no Critical or Minor findings. A switch scheduled exactly at SafeUntil was stopped before pending handoff. Board tight-window regression reproduced: candidate Accepted, then VerifiedSuffixExhausted before switch. Fix reserves one 30ms scheduler slot before frontier; verifying RED→GREEN with shortened budget and valid detour.
Review rulings: controller stopping behavior is outside reference-stream scope; timing margins need later flight evidence; existing sensor20/30ms failures preserved; ORB/window verification performed separately below. No further reviewer exclusions.

Tight-window review regression GREEN on board: shortened-budget candidate now activates before frontier. First full run exposed priority fixture borderline geometry: slower initial phase plus .04m voxel and map publication latency left too little lateral displacement for its synthetic minimum-jerk detour. Test-only y offset moved to .03999 (same controlled boundary as tight test), so this policy test has a genuinely feasible detour; full production collision validation remains unchanged. Existing real manager/core replan contracts cover solver behavior separately.

Verification: reviewed ARM64 all-target build passed, formal binary SHA256 ce860a28a8f3365259ba6499ec99304f636f3a75f8b54e334a88a7398c1543ff. Full CTest with DISPLAY=:0/EGO_TEST_DESKTOP=1: 61 total, 59 passed, 0 skipped, 2 pre-existing sensor20/30ms contract failures. All 9 added test entries passed (front default plus explicit front, behind, late, priority, close, invalidate, tight, suffix). Actual planning desktop ready/gray/z-up framebuffer contracts also passed. No controller integration and no Git commit/push.
Final Important fix verified RED→GREEN: tight case Accepted then premature Stop in old scheduling; reserves30ms before safe frontier, shortened solve budget and successful C2 handoff now pass. No remaining review findings or deferred minors.

ORB integration: formal binary with real recorded RGB-D + ORB handheld odometry, DISPLAY=:0, exit0. Test-only mission goal1.5m/horizon0.8m/progress0.15m/terminal0.25m forces multiple segments without changing shipped YAML. 5 actual trajectory IDs, 4 switches, 598 finite strictly increasing samples, 139 safety checks, ReachedGoal. Maximum p/v/a switch error1.0547144590702524e-15. First start state_id1, raw Unknown and point_free=true. Stop has no subsequent CSV sample. Captured application windows; final screenshot visibly shows EXEC_TRAJ/trajectory=5, matching logs. Earlier screenshot association is asynchronous and may show previous display frame.
Retained export: safety-output/tight and safety-output/late contain real ActiveTrajectoryWriter CSV, activation/stop events and metadata. Tight switches successfully; late solver gets29 old-trajectory samples while independent safety checks continue, then VerifiedSuffixExhausted and no revival.
Ruling: policy fault injection uses deterministic real splines in real OccupancyMapper/runtime/validator/writer to isolate scheduling deadlines; existing real manager/core tests and formal ORB window replay exercise the actual solver. Cost: injected detour is not evidence of real-flight obstacle avoidance capability.
Task 4: complete. Virtual reference-stream scope only; controller and flight integration remain future work. All completion evidence under board backup directory; fresh review fix complete, no deferred minors. No commit/push requested or performed.
