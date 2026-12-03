# Task 3 ledger — plan: 2026-12-02-ros-free-replanning-trajectory-output.md

Base: board formal repo 4f17a0d. Tasks 1/2 already completed; baseline 5 relevant tests passed.

Scope: only Task 3; implement EGO-style manager/FSM, asynchronous rolling handoff, virtual execution, logging and active viewer layer. No controller integration.

Ruling: use separate ego_replan_fsm.h/.cpp, planner_manager.h/.cpp and plan_container.h, matching upstream responsibilities. OnlinePlanningSession selects this runtime for mission-config. PlanningRuntime and PlanningFsm remain explicit legacy probes/preview; candidate acceptance and flight states stay separate.
Ruling: work against the board formal checkout as previously authorized. A source/binary backup is in logs/ego/task3-migration.nQEZhv; local /tmp/ego-task3-source is a transport/edit staging copy of that checkout, not the deliverable.
Ruling: Task 4 suffix collision algorithm is not implemented in Task 3. A separate worker conservatively revalidates the entire active curve on changed maps; sampling and handoffs require an exact current-map certificate. Pending certification suppresses samples and is time bounded. Collision/invalid input stops the virtual stream. This can stop for obstacles behind the execution point until Task 4.

Pre-flight: Task 1 mission horizon/distances/rest flag must reach manager/FSM (previously only goal/frame/yaw reached preview runtime).
Pre-flight: Task 2 TimedTrajectory and ActiveTrajectoryWriter feed a separate bounded output queue. Fast scheduler performs no solve, collision tree or file IO.

Steps:
- [x] manager: global reference, local target, rollback, nonzero boundary and bounded retry
- [x] FSM: original states, measured initial start, old-curve timed start, asynchronous handoff
- [x] scheduling: IO/safety isolation, current-map gates, deadlines, stop/reached events
- [x] application: mission routing, active CSV, events and active visualization
- [x] board build + focused real-component contracts + full existing suite
- [x] final review and board documentation

Manager RED: target.valid failed against empty manager; GREEN: real board manager test passed.
FSM RED: no activation with empty FSM. First integrated run exposed redundant terminal replans (ReachedGoal eventually, but near-zero velocity switches) and application test's lack of refreshed odometry during 500ms lead.
Fresh reviewer: task3_review reviewed all new/changed modules read-only. Findings: final-segment exhaustion retry; absolute-time endpoint rounding; state freshness race from sampling clock before lock; candidate attitude exception leaking into runtime failure. Fix pass is adding focused regression coverage and correcting these four. Also correcting candidate validation reason and validation-only timing.
Ruling: application contract must feed fresh odometry while waiting for scheduled activation; increasing the production freshness limit to make a single stale fixture pass would conceal a real input requirement.
Ruling: exact advertised end time is mapped explicitly to curve.duration() in the scheduler and writer. Other out-of-range sampling remains rejected.
Ruling: asynchronous candidate attitude construction/certification belongs on worker; any candidate-specific failure rejects it while retaining the certified active parent.

Verification: formal ARM64 release all-target build passed. Six focused task3 contracts passed. Full CTest 51: 43 passed, 6 headless rendering skips, 2 pre-existing failures (host_pair_gate_contract, app_preflight_contract); both assert a 20ms boundary while the unchanged starting board sensor header uses 30ms. Baseline binary reproduction and final entry preflight recorded separately.
Final review: fresh read-only reviewer; all four important findings corrected in one fix pass. RED→GREEN confirmed for terminal completion, concurrent fresh odometry, endpoint rounding and interior attitude proof. Candidate conversion and proof moved outside shared lock and guarded as rejection. Validation-only timing and validation rejection reasons corrected.
Ruling: preserve user's pre-existing 30ms sensor change rather than overwrite it or silently retarget unrelated tests. Cost: complete suite retains two known failures outside Task3.
Ruling: t_run_s uses planning-session creation as the explicit steady-clock origin; clock_origin_steady_ns links it to absolute host timing. Cost: consumers assuming process launch as literal zero must use the logged origin.
Task 3: complete; task 4 suffix geometry and obstacle-time safety replanning remain pending. No controller commands or push performed in this task.
