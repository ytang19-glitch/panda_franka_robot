**Your joint margin did not improve because the code calculated a score without using it to change the joint trajectory.**

The main reasons were:

1. **The cost was calculated after planning.**  
   `computeCartesianPath()` generated the joint path before `scoreProcess()` evaluated it. Increasing `joint_limit_cost_weight` therefore changed only the reported score.

2. **The optimization switch was inactive.**  
   Launch passed `optimize_joint_path`, but the C++ never read or used it.

3. **Several parameters had no effect.**  
   Parameters such as `tcp_minimum_joint_margin_rad` were not read by this implementation.

4. **Execution replanned the process path.**  
   Any future optimization must also run after this replanning step, otherwise execution could bypass the optimized preview.

5. **The launch contained a separate typo.**  
   `dexaefault_value` should be `default_value`. If present in the running file, it prevents startup.

**Required fix:** connect joint-margin optimization to IK or joint-path optimization **before time parameterization**, preserving TCP position and orientation and checking collisions and continuity. Then compare baseline and surfacing under identical conditions.

## Follow-up: zero penalty and an unchanged minimum margin

See [FR3: why adding a surfacing cost did not improve the minimum joint margin](FR3_JOINT_MARGIN_COST_NO_IMPROVEMENT_2026-12-07.md) for the threshold-based zero penalty, the fixed-first-point bound, local search limitations and the reported speed failure. It separates the checked-in scoring-only tracker from the user's locally modified optimizer and identifies which observations still need local verification.
