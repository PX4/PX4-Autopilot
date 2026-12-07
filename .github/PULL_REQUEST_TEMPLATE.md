<!--
General tips:
 - Make it as short as possible while conveying the main point. It should be possible to very
   quickly understand the change at a high level.
 - Include optional sections only if they add value.
 - If long sections are needed, use `###` subheadings to make them easier to read.
 - Do not restate the diff, list all commits, provide a list of changed files, or provide other
   information already readily available outside the PR description.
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

Optional, but recommended for nontrivial PRs. Passing build/CI are not worth mentioning.

Provide enough results to show the change works as intended. Include all preconditions, sim target,
non-default parameters, user inputs etc required to reproduce, but aim for the simplest possible
setup.

Testing results may include:

 - Simulation or real flight logs (png plots or https://review.px4.io/)
 - Console output
 - CI runs (only if change is about CI)
 - Performance measurements on hardware (cpuload, perf counters) if performance is expected to change

## Context

Optional. If relevant:
 - Previous similar contributions
 - Related links to other projects, discussions, research
 - Background information which not every reviewer may need to read
