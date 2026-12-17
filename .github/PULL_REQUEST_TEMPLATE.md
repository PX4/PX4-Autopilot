<!--
General tips:
 - Most PRs need under ~100 words outside Testing. Problem and Solution: 1-3 sentences each.
 - Write prose. Use a list only for several independent changes.
 - Include optional sections only if they add value.
 - Do not repeat the title, restate the diff, list commits or changed files, or add other
   information already available outside the PR description.
-->

## Summary

Optional. Short 1 or 2 sentence summary if the other sections are longer.


## Problem

Fixes #{Github issue ID}.

Description of the problem addressed / why the change is needed.


## Solution

High level description of the changes.


## Alternatives

Optional. If alternatives are available or were considered, briefly outline them and the tradeoffs
involved.


## Testing

Optional, but recommended for nontrivial PRs. Passing build/CI is not worth mentioning.

State setup and result in a few lines: sim target or vehicle, non-default parameters, what was
done, what it showed. Use the simplest setup that shows the change works, and link details:

 - Simulation or real flight logs (png plots or https://review.px4.io/)
 - Console output
 - CI runs (only if change is about CI)
 - Performance measurements on hardware (cpuload, perf counters) if performance is expected to change

## Context

Optional. If relevant:
 - Previous similar contributions
 - Related links to other projects, discussions, research
 - Background information which not every reviewer may need to read
