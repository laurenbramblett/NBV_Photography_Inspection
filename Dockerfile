# Headless replication of "Take Your Best Shot: Sampling-Based Planning for
# Autonomous Photography" (ICRA 2025) with GNU Octave instead of MATLAB.
#
#   docker build -t nbv_photography:demo .
#   docker run --rm -v "$PWD/out:/out" nbv_photography:demo
#
# Options: -e SEEDS="0 1 2" -e JOBS=2 -e NBV_MAX_STEPS=1200
# The generated code in codegen/ and the .mexw64 file are not used.
FROM gnuoctave/octave:9.4.0

WORKDIR /opt/nbv
COPY targetCoverage_NBV_Proposed.m targetCoverage_withFrontiers.m ./
COPY utils ./utils
COPY docker ./docker
RUN mkoctfile -O2 -Wall -o docker/octave/stubs/codegenPathPlanner_mex.oct docker/octave/hybrid_astar.cc \
 && useradd --create-home demo \
 && install -d -o demo -g demo /out

USER demo
CMD ["bash", "docker/run_demo.sh"]
