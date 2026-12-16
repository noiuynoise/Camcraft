#!/bin/bash
# run_all.sh <model> <arg>   : the standard table for one model. Run it alone on the machine for timings.
cd "$(dirname "$0")"; B=./target/release/bench
for c in wall:1.464:0 wall:1.464:17 wall:0.3:17 wall:0.05:17 film:0.3:17 film:0.05:0 plate:3:300; do $B $1 $2 $c; done
$B $1 $2 s out/dense-2000-s.f64
$B $1 $2 q out/dense-500-q.f64
