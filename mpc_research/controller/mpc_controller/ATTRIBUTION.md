The architecture was reviewed against Mohamed Elgouhary / ICPS-LAB-WVU/MPC,
commit 0c1474595033190a0142853b915b311059cec21f, and the standard
linear time-varying bicycle MPC formulation. This package is an independent
implementation, not a source-code port. No upstream CSV/map is used.

Upstream package.xml and setup.py leave the core license as TODO. The README
only identifies the MIT header on utils.py; it does not establish a license
for mpc.py. For that reason, upstream solver/node/helper code was not copied
into this package. The inspected source and metadata are archived under
experiments/mpc_baseline/upstream_review for local review and provenance.
